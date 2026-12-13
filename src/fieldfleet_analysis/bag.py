"""Read and validate the FieldFleet v1 telemetry stream in a ROS 2 bag."""

import json
import math
import struct
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

TOPIC = "/fieldfleet/frames"
MESSAGE_TYPE = "std_msgs/msg/String"
SCHEMA_VERSION = 1


class BagError(ValueError):
    """A bag could not be read as a FieldFleet run."""


@dataclass(frozen=True)
class Drone:
    id: int
    position_m: tuple[float, float, float]
    state: str
    failed: bool
    task_id: int | None


@dataclass(frozen=True)
class Bounds:
    xmin_m: float
    ymin_m: float
    xmax_m: float
    ymax_m: float


@dataclass(frozen=True)
class Event:
    kind: str
    drone_id: int | None
    detail: str


@dataclass(frozen=True)
class Frame:
    scenario: str
    seed: int
    tick: int
    time_s: float
    bag_stamp_ns: int
    drones: tuple[Drone, ...]
    completed_tasks: int
    total_tasks: int
    min_separation_m: float | None
    events: tuple[Event, ...]
    no_fly_zones: tuple[Bounds, ...] | None


@dataclass(frozen=True)
class Run:
    frames: tuple[Frame, ...]
    stream_sha256: str


def _object(value: object, name: str) -> dict:
    if not isinstance(value, dict):
        raise BagError(f"{name} must be an object")
    return value


def _array(value: object, name: str) -> list:
    if not isinstance(value, list):
        raise BagError(f"{name} must be an array")
    return value


def _string(value: object, name: str) -> str:
    if not isinstance(value, str):
        raise BagError(f"{name} must be a string")
    return value


def _integer(value: object, name: str, *, signed: bool = False) -> int:
    if type(value) is not int or (not signed and value < 0):
        expected = "an integer" if signed else "a non-negative integer"
        raise BagError(f"{name} must be {expected}")
    return value


def _number(value: object, name: str) -> float:
    try:
        if type(value) in (int, float) and math.isfinite(value):
            return float(value)
    except OverflowError:
        pass
    raise BagError(f"{name} must be a finite number")


def _nullable_id(value: object, name: str) -> int | None:
    return None if value is None else _integer(value, name)


def _drone(value: object, name: str) -> Drone:
    value = _object(value, name)
    failed = value["failed"]
    if type(failed) is not bool:
        raise BagError(f"{name}.failed must be a boolean")
    return Drone(
        id=_integer(value["id"], f"{name}.id"),
        position_m=(
            _number(value["x_m"], f"{name}.x_m"),
            _number(value["y_m"], f"{name}.y_m"),
            _number(value["z_m"], f"{name}.z_m"),
        ),
        state=_string(value["state"], f"{name}.state"),
        failed=failed,
        task_id=_nullable_id(value["task_id"], f"{name}.task_id"),
    )


def _event(value: object, name: str) -> Event:
    value = _object(value, name)
    kind = _string(value["kind"], f"{name}.kind")
    if not kind or kind.lower() != kind:
        raise BagError(f"{name}.kind must be a non-empty lowercase string")
    return Event(kind, _nullable_id(value["drone_id"], f"{name}.drone_id"),
                 _string(value["detail"], f"{name}.detail"))


def _bounds(value: object, name: str) -> Bounds:
    value = _object(value, name)
    keys = ("xmin_m", "ymin_m", "xmax_m", "ymax_m")
    bounds = Bounds(*(_number(value[key], f"{name}.{key}") for key in keys))
    if bounds.xmin_m >= bounds.xmax_m or bounds.ymin_m >= bounds.ymax_m:
        raise BagError(f"{name} must have ordered bounds and positive area")
    return bounds


def _parse_frame(payload: str, stamp_ns: int) -> Frame:
    data = _object(json.loads(payload), "frame")
    if _integer(data["schema_version"], "schema_version") != SCHEMA_VERSION:
        raise BagError(f"unsupported schema_version {data['schema_version']}")
    drones = tuple(
        _drone(value, f"drones[{index}]")
        for index, value in enumerate(_array(data["drones"], "drones"))
    )
    if len({drone.id for drone in drones}) != len(drones):
        raise BagError("drones contains duplicate IDs")
    events = tuple(
        _event(value, f"events[{index}]")
        for index, value in enumerate(_array(data["events"], "events"))
    )
    zones = None
    if "no_fly_zones" in data:
        zones = tuple(
            _bounds(value, f"no_fly_zones[{index}]")
            for index, value in enumerate(_array(data["no_fly_zones"], "no_fly_zones"))
        )
    completed = _integer(data["completed_tasks"], "completed_tasks")
    total = _integer(data["total_tasks"], "total_tasks")
    if completed > total:
        raise BagError("completed_tasks exceeds total_tasks")
    separation = data["min_separation_m"]
    if separation is not None:
        separation = _number(separation, "min_separation_m")
        if separation < 0:
            raise BagError("min_separation_m must be non-negative")
    return Frame(
        scenario=_string(data["scenario"], "scenario"),
        seed=_integer(data["seed"], "seed", signed=True),
        tick=_integer(data["tick"], "tick"),
        time_s=_number(data["time_s"], "time_s"),
        bag_stamp_ns=stamp_ns,
        drones=drones,
        completed_tasks=completed,
        total_tasks=total,
        min_separation_m=separation,
        events=events,
        no_fly_zones=zones,
    )


def _validate_order(frame: Frame, previous: Frame | None) -> None:
    if previous is None:
        if frame.no_fly_zones is None:
            raise BagError("first frame is missing 'no_fly_zones'")
        return
    if (frame.scenario, frame.seed) != (previous.scenario, previous.seed):
        raise BagError("scenario and seed must stay constant within a bag")
    if frame.completed_tasks < previous.completed_tasks:
        raise BagError("completed_tasks decreased")
    if frame.tick <= previous.tick:
        raise BagError("ticks must increase strictly")
    if frame.time_s <= previous.time_s:
        raise BagError("simulation times must increase strictly")
    if frame.bag_stamp_ns <= previous.bag_stamp_ns:
        raise BagError("bag timestamps must increase strictly")


def load_bag(bag_dir: str | Path) -> Run:
    """Read one rosbag2 directory, returning a validated run or raising BagError."""
    bag_dir = Path(bag_dir)
    if not (bag_dir / "metadata.yaml").is_file():
        raise BagError("expected a rosbag2 directory containing metadata.yaml")
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    frames = []
    digest = sha256()
    try:
        with Reader(bag_dir) as reader:
            connections = [conn for conn in reader.connections if conn.topic == TOPIC]
            if not connections:
                raise BagError(f"missing required topic {TOPIC}")
            for conn in connections:
                if conn.msgtype != MESSAGE_TYPE or conn.ext.serialization_format != "cdr":
                    raise BagError(f"{TOPIC} must use CDR {MESSAGE_TYPE}")
            for index, (_, stamp, raw) in enumerate(reader.messages(connections), start=1):
                # Library decoder failures vary with the corrupt CDR field.
                try:
                    message = typestore.deserialize_cdr(raw, MESSAGE_TYPE)
                except Exception as exc:
                    raise BagError(f"frame {index} at bag stamp {stamp}: invalid CDR string") from exc
                try:
                    frame = _parse_frame(message.data, stamp)
                    _validate_order(frame, frames[-1] if frames else None)
                except KeyError as exc:
                    raise BagError(f"frame {index} at bag stamp {stamp}: missing field {exc}") from exc
                except ValueError as exc:
                    raise BagError(f"frame {index} at bag stamp {stamp}: {exc}") from exc
                frames.append(frame)
                digest.update(struct.pack(">qQ", stamp, len(raw)))
                digest.update(raw)
    except BagError:
        raise
    except Exception as exc:
        raise BagError(f"could not read rosbag2 storage: {exc}") from exc
    if not frames:
        raise BagError(f"{TOPIC} contains no frames")
    return Run(tuple(frames), digest.hexdigest())
