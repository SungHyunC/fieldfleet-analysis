"""Generate a small, fully synthetic example rosbag2 for the quick start."""

import argparse
import json
from collections.abc import Iterator
from itertools import combinations
from math import dist
from pathlib import Path

from rosbags.rosbag2 import StoragePlugin, Writer, WriterError
from rosbags.typesys import Stores, get_typestore

from .bag import MESSAGE_TYPE, SCHEMA_VERSION, TOPIC

SCENARIO = "Synthetic survey with a vehicle failure"
SEED = 42
PERIOD_NS = 2_000_000_000
FIRST_STAMP_NS = 1_000_000_000

ROUTES = (
    ((4, 4), (13, 4), (22, 4), (31, 4), (41, 4), (52, 4), (61, 4), (64, 8),
     (64, 14), (64, 20), (59, 23), (54, 23), (49, 23)),
    ((4, 21), (12, 16), (22, 10), (23, 19), (23, 28)),
    ((4, 42), (13, 42), (22, 42), (31, 42), (41, 42), (50, 42), (59, 42), (64, 38),
     (64, 33), (59, 32), (50, 32), (41, 34), (32, 34)),
)
COMPLETED = (0, 0, 1, 1, 1, 2, 2, 3, 3, 4, 4, 4, 5)
EVENTS = {
    0: [{"kind": "transition", "drone_id": None, "detail": "Three vehicles began the synthetic survey."}],
    2: [{"kind": "separation", "drone_id": None, "detail": "Drones 0 and 1 passed 6 m apart at this sample."}],
    4: [{"kind": "crash", "drone_id": 1, "detail": "Injected failure at the last observed pose on drone 1's route."}],
    5: [{"kind": "reassignment", "drone_id": 2, "detail": "Task 1 was reassigned from drone 1 to drone 2."}],
    12: [{"kind": "transition", "drone_id": None, "detail": "The sample ended with five of six tasks complete."}],
}


def _frames() -> Iterator[dict]:
    for tick, completed in enumerate(COMPLETED):
        failed = tick >= len(ROUTES[1]) - 1
        positions = [(*route[min(tick, len(route) - 1)], 6) for route in ROUTES]
        task_ids = (0 if tick < 3 else 3 if tick < 8 else 4,
                    None if failed else 1, 2 if tick < 5 else 1 if tick < 9 else 5)
        drones = []
        for drone_id, (x, y, z) in enumerate(positions):
            is_failed = drone_id == 1 and failed
            drones.append({
                "id": drone_id, "x_m": x, "y_m": y, "z_m": z,
                "state": "failed" if is_failed else "survey",
                "failed": is_failed, "task_id": task_ids[drone_id],
            })
        active = [positions[drone["id"]] for drone in drones if not drone["failed"]]
        frame = {
            "schema_version": SCHEMA_VERSION, "scenario": SCENARIO, "seed": SEED,
            "tick": tick, "time_s": tick * PERIOD_NS / 1_000_000_000, "drones": drones,
            "completed_tasks": completed, "total_tasks": 6,
            "min_separation_m": min((dist(left, right) for left, right in combinations(active, 2)), default=None),
            "events": EVENTS.get(tick, []),
        }
        if tick == 0:
            frame["no_fly_zones"] = [{"xmin_m": 28, "ymin_m": 16, "xmax_m": 46, "ymax_m": 29}]
        yield frame


def generate_demo_bag(bag_dir: str | Path) -> Path:
    """Write the deterministic example as a new SQLite3 rosbag2 directory."""
    bag_dir = Path(bag_dir)
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    string_type = typestore.types[MESSAGE_TYPE]
    with Writer(bag_dir, version=8, storage_plugin=StoragePlugin.SQLITE3) as writer:
        connection = writer.add_connection(TOPIC, MESSAGE_TYPE, typestore=typestore)
        for frame in _frames():
            stamp = FIRST_STAMP_NS + frame["tick"] * PERIOD_NS
            message = string_type(data=json.dumps(frame, separators=(",", ":"), allow_nan=False))
            writer.write(connection, stamp, typestore.serialize_cdr(message, MESSAGE_TYPE))
    return bag_dir


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m fieldfleet_analysis.demo",
                                     description="Write a synthetic FieldFleet demonstration bag.")
    parser.add_argument("bag_dir", type=Path, help="new rosbag2 output directory")
    args = parser.parse_args(argv)
    try:
        bag = generate_demo_bag(args.bag_dir)
    except (OSError, WriterError) as exc:
        parser.exit(1, f"{parser.prog}: error: {exc}\n")
    print(f"Wrote synthetic SQLite3 rosbag2 to {bag}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
