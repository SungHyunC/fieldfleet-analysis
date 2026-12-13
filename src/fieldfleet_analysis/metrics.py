"""Metrics from sampled poses and discrete events."""

from collections import Counter, defaultdict
from dataclasses import dataclass
from itertools import combinations, pairwise
from math import dist

from .bag import Bounds, Drone, Event, Frame, Run


@dataclass(frozen=True)
class TimedEvent:
    tick: int
    time_s: float
    bag_stamp_ns: int
    event: Event


@dataclass(frozen=True)
class DroneMetrics:
    drone_id: int
    pose_samples: int
    path_length_m: float | None
    observed_tasks: int | None
    assignment_coverage_pct: float | None
    failed: bool
    reassignments: int
    min_separation_m: float | None
    elapsed_s: float | None


@dataclass(frozen=True)
class RunMetrics:
    path_length_m: float | None
    completed_tasks: int
    total_tasks: int
    completion_pct: float | None
    failed_drones: int
    reassignments: int
    min_separation_m: float | None
    separation_samples: int
    elapsed_s: float


@dataclass(frozen=True)
class Analysis:
    run: RunMetrics
    drones: tuple[DroneMetrics, ...]
    events: tuple[TimedEvent, ...]
    tracks: dict[int, tuple[tuple[Drone, ...], ...]]
    crash_positions: dict[int, tuple[float, float, float]]
    no_fly_zones: tuple[Bounds, ...]
    warnings: tuple[str, ...]


def _percent(numerator: int, denominator: int) -> float | None:
    return 100 * (numerator / denominator) if denominator else None


def summarize(run: Run) -> Analysis:
    """Summarize a validated run and prepare its plot geometry."""
    first, last = run.frames[0], run.frames[-1]
    events = []
    reassignments = Counter()
    failures: dict[int, int] = {}
    failure_positions = {}
    sightings: dict[int, list[tuple[int, Frame, Drone]]] = defaultdict(list)
    closest_peers: dict[int, float] = {}
    zone_sets = []
    separation = []

    for index, frame in enumerate(run.frames):
        if frame.no_fly_zones is not None:
            zone_sets.append(frozenset(frame.no_fly_zones))
        if frame.min_separation_m is not None:
            separation.append(frame.min_separation_m)
        for event in frame.events:
            events.append(TimedEvent(frame.tick, frame.time_s, frame.bag_stamp_ns, event))
            if event.drone_id is not None:
                sightings.setdefault(event.drone_id, [])
            if event.kind == "reassignment":
                reassignments[event.drone_id] += 1
            if event.kind == "crash" and event.drone_id is not None:
                failures.setdefault(event.drone_id, index)

        for drone in frame.drones:
            sightings[drone.id].append((index, frame, drone))
            if drone.failed:
                failures.setdefault(drone.id, index)
            if failures.get(drone.id) == index:
                failure_positions[drone.id] = drone.position_m

        active = [drone for drone in frame.drones if drone.id not in failures]
        for left, right in combinations(active, 2):
            distance = dist(left.position_m, right.position_m)
            for drone_id in (left.id, right.id):
                closest_peers[drone_id] = min(distance, closest_peers.get(drone_id, distance))

    warnings = []
    if not separation:
        warnings.append("No fleet separation values were logged.")
    elif len(separation) < len(run.frames):
        omitted = len(run.frames) - len(separation)
        warnings.append(f"Fleet separation was null in {omitted} of {len(run.frames)} frames.")
    if len(set(zone_sets)) > 1:
        warnings.append("No-fly bounds changed between frames. The plot includes all logged bounds.")
    if any(frame.total_tasks != last.total_tasks for frame in run.frames):
        warnings.append("Total task count changed. Coverage uses the final logged total.")
    if any(item.event.kind == "crash" and item.event.drone_id is None for item in events):
        warnings.append("At least one crash has no drone ID and cannot be attributed to a drone.")
    if reassignments[None]:
        warnings.append(f"{reassignments[None]} reassignment event(s) have no drone ID.")
    if not any(sightings.values()):
        warnings.append("No drone positions were logged.")

    drones = []
    tracks = {}
    for drone_id, samples in sorted(sightings.items()):
        failure_index = failures.get(drone_id)
        in_scope = [item for item in samples if failure_index is None or item[0] <= failure_index]
        segments: list[list[Drone]] = []
        previous_index = -2
        for index, _, drone in in_scope:
            if index != previous_index + 1:
                segments.append([])
            segments[-1].append(drone)
            previous_index = index
        tracks[drone_id] = tuple(tuple(segment) for segment in segments)
        if failure_index is not None and drone_id not in failure_positions:
            warnings.append(f"Drone {drone_id} has no pose at its first reported failure.")
        if not in_scope:
            warnings.append(f"Drone {drone_id} has no pose in its metric window.")
            path, tasks, elapsed = None, None, None
        else:
            expected = (failure_index + 1) if failure_index is not None else len(run.frames)
            if missing := expected - len(in_scope):
                warnings.append(f"Drone {drone_id} has no pose in {missing} of {expected} frames before or at its endpoint.")
            path = sum(
                dist(left.position_m, right.position_m)
                for segment in segments
                for left, right in pairwise(segment)
            )
            tasks = len({drone.task_id for _, _, drone in in_scope if drone.task_id is not None})
            endpoint = run.frames[failure_index] if failure_index is not None else in_scope[-1][1]
            elapsed = endpoint.time_s - in_scope[0][1].time_s
            if tasks > last.total_tasks:
                warnings.append(f"Drone {drone_id} has more observed task IDs than the final task total.")
        drones.append(DroneMetrics(
            drone_id=drone_id,
            pose_samples=len(in_scope),
            path_length_m=path,
            observed_tasks=tasks,
            assignment_coverage_pct=_percent(tasks, last.total_tasks) if tasks is not None else None,
            failed=failure_index is not None,
            reassignments=reassignments[drone_id],
            min_separation_m=closest_peers.get(drone_id),
            elapsed_s=elapsed,
        ))

    path_lengths = [drone.path_length_m for drone in drones if drone.path_length_m is not None]
    zones = dict.fromkeys(zone for frame in run.frames for zone in frame.no_fly_zones or ())
    return Analysis(
        run=RunMetrics(
            path_length_m=sum(path_lengths) if path_lengths else None,
            completed_tasks=last.completed_tasks,
            total_tasks=last.total_tasks,
            completion_pct=_percent(last.completed_tasks, last.total_tasks),
            failed_drones=len(failures),
            reassignments=sum(reassignments.values()),
            min_separation_m=min(separation, default=None),
            separation_samples=len(separation),
            elapsed_s=last.time_s - first.time_s,
        ),
        drones=tuple(drones),
        events=tuple(events),
        tracks=tracks,
        crash_positions=failure_positions,
        no_fly_zones=tuple(zones),
        warnings=tuple(warnings),
    )
