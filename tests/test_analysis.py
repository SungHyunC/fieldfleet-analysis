import csv
import json
import sqlite3
import subprocess
import sys
from contextlib import closing
from math import sqrt

import pytest
from PIL import Image
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_typestore

from fieldfleet_analysis import BagError, load_bag, summarize, write_outputs
from fieldfleet_analysis.demo import generate_demo_bag


def pose(drone_id, xyz, task_id, *, failed=False):
    x, y, z = xyz
    return {"id": drone_id, "x_m": x, "y_m": y, "z_m": z,
            "state": "failed" if failed else "flight", "failed": failed, "task_id": task_id}


def event(kind, drone_id, detail):
    return {"kind": kind, "drone_id": drone_id, "detail": detail}


@pytest.fixture
def frames():
    positions = [
        [pose(0, (0, 0, 0), 0), pose(1, (0, 0, 10), 1)],
        [pose(0, (3, 4, 0), 0), pose(1, (3, 4, 12), 1)],
        [pose(0, (3, 4, 12), 1), pose(1, (3, 4, 15), None, failed=True)],
        [pose(0, (0, 0, 12), 1), pose(1, (99, 99, 15), None, failed=True)],
    ]
    rows = []
    for tick, time_s in enumerate((10, 11, 13, 14)):
        rows.append({
            "schema_version": 1, "scenario": "fixture", "seed": -7, "tick": 2 * tick,
            "time_s": time_s, "drones": positions[tick], "completed_tasks": (0, 1, 1, 2)[tick],
            "total_tasks": 4, "min_separation_m": (10, 12, None, None)[tick], "events": [],
        })
    rows[0]["no_fly_zones"] = [{"xmin_m": 1, "ymin_m": -1, "xmax_m": 2, "ymax_m": 0}]
    rows[2]["events"] = [event("crash", 1, "Fixture failed"), event("reassignment", 0, "Task 1 | picked up")]
    rows[3]["events"] = [event("reassignment", None, "Unattributed")]
    return rows


def write_bag(path, messages, topic="/fieldfleet/frames", msgtype="std_msgs/msg/String", stamps=None):
    types = get_typestore(Stores.ROS2_HUMBLE)
    with Writer(path, version=9, storage_plugin=StoragePlugin.SQLITE3) as writer:
        connection = writer.add_connection(topic, msgtype, typestore=types)
        for index, value in enumerate(messages):
            if isinstance(value, bytes):
                payload = value
            else:
                data = json.dumps(value) if isinstance(value, dict) else value
                payload = types.serialize_cdr(types.types[msgtype](data=data), msgtype)
            stamp = stamps[index] if stamps is not None else (index + 1) * 1_000_000
            writer.write(connection, stamp, payload)
    return path


def test_independent_fixture_metrics(tmp_path, frames):
    bag = write_bag(tmp_path / "bag", frames)
    run = load_bag(bag)
    assert run.frames[0].seed == -7
    assert run.frames[0].no_fly_zones[0].ymin_m == -1
    assert run.frames[1].no_fly_zones is None
    assert run.frames[-1].tick == 6

    result = summarize(run)
    a, b = result.drones
    assert a.path_length_m == 5 + 12 + 5
    assert b.path_length_m == pytest.approx(sqrt(3**2 + 4**2 + 2**2) + 3)
    assert result.run.path_length_m == pytest.approx(22 + sqrt(29) + 3)
    assert (a.elapsed_s, b.elapsed_s, result.run.elapsed_s) == (4, 3, 4)
    assert (a.pose_samples, b.pose_samples) == (4, 3)
    assert (a.failed, b.failed, result.run.failed_drones) == (False, True, 1)
    assert (a.reassignments, b.reassignments, result.run.reassignments) == (1, 0, 2)
    assert (a.min_separation_m, b.min_separation_m, result.run.min_separation_m) == (10, 10, 10)
    assert result.run.separation_samples == 2
    assert (a.observed_tasks, b.observed_tasks) == (2, 1)
    assert (a.assignment_coverage_pct, b.assignment_coverage_pct, result.run.completion_pct) == (50, 25, 50)
    assert result.crash_positions == {1: (3, 4, 15)}


def test_output_render_and_event_timeline(tmp_path, frames):
    bag = write_bag(tmp_path / "bag", frames)
    out = tmp_path / "report"
    result = subprocess.run([sys.executable, "-m", "fieldfleet_analysis", str(bag), "--output", str(out)],
                            capture_output=True, text=True, check=True)
    assert "Fleet separation was null in 2 of 4 frames" in result.stderr
    assert {path.name for path in out.iterdir()} == {"trajectories.png", "summary.csv", "events.csv", "report.md"}
    with Image.open(out / "trajectories.png") as image:
        assert image.format == "PNG" and image.width >= 1200
        pixels = {color for _, color in image.convert("RGB").getcolors(image.width * image.height)}
        assert {(0, 119, 164), (183, 90, 16), (170, 41, 66), (166, 151, 162)} <= pixels
    with (out / "summary.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert [row["scope"] for row in rows] == ["run", "drone", "drone"]
    assert rows[0]["drone_id"] == "" and rows[0]["completion_pct"] == "50.0"
    assert rows[2]["failed_drones"] == "1" and rows[2]["assignment_coverage_pct"] == "25.0"
    with (out / "events.csv").open(encoding="utf-8", newline="") as stream:
        timeline = list(csv.DictReader(stream))
    assert [(row["kind"], row["tick"], row["drone_id"]) for row in timeline] == [
        ("crash", "4", "1"), ("reassignment", "4", "0"), ("reassignment", "6", ""),
    ]
    report = (out / "report.md").read_text(encoding="utf-8")
    assert "| 4 | 13 | reassignment | 0 | Task 1 &#124; picked up |" in report
    assert load_bag(bag).stream_sha256 in report


def test_synthetic_demo_round_trip_uses_sqlite_and_cdr(tmp_path):
    bag = generate_demo_bag(tmp_path / "demo")
    db_path, = bag.glob("*.db3")
    with closing(sqlite3.connect(db_path)) as db:
        assert db.execute("SELECT name, type, serialization_format FROM topics").fetchone() == (
            "/fieldfleet/frames", "std_msgs/msg/String", "cdr",
        )
        assert db.execute("SELECT COUNT(*) FROM messages").fetchone() == (13,)
    run = load_bag(bag)
    other = load_bag(generate_demo_bag(tmp_path / "second-demo"))
    assert run.stream_sha256 == other.stream_sha256
    assert run.frames[0].scenario.startswith("Synthetic survey") and run.frames[0].seed == 42
    metrics = summarize(run).run
    assert (metrics.completed_tasks, metrics.total_tasks, metrics.elapsed_s) == (5, 6, 24)
    assert (metrics.failed_drones, metrics.reassignments, metrics.min_separation_m) == (1, 1, 6)


@pytest.mark.parametrize(("topic", "msgtype", "messages", "error"), [
    ("/other", "std_msgs/msg/String", ["other"], "missing required topic"),
    ("/fieldfleet/frames", "std_msgs/msg/Int32", [17], "must use CDR"),
    ("/fieldfleet/frames", "std_msgs/msg/String", [], "contains no frames"),
    ("/fieldfleet/frames", "std_msgs/msg/String", [b"bad"], "invalid CDR string"),
    ("/fieldfleet/frames", "std_msgs/msg/String", ["{"], "Expecting property name"),
])
def test_bag_errors(tmp_path, topic, msgtype, messages, error):
    bag = write_bag(tmp_path / "bad", messages, topic, msgtype)
    with pytest.raises(BagError, match=error):
        load_bag(bag)


@pytest.mark.parametrize(("index", "patch", "error"), [
    (0, {"schema_version": True}, "schema_version must be"),
    (0, {"schema_version": 2}, "unsupported schema_version"),
    (0, {"time_s": float("nan")}, "time_s must be a finite number"),
    (0, {"completed_tasks": 8}, "completed_tasks exceeds total_tasks"),
    (0, {"drones": [{"failed": False}]}, "missing field 'id'"),
    (0, {"drones": [pose(0, (0, 0, 0), 0)] * 2}, "duplicate IDs"),
    (0, {"events": [event("Crash", 1, "Bad casing")]}, "lowercase"),
    (1, {"seed": 12}, "scenario and seed must stay constant"),
    (1, {"tick": 0}, "ticks must increase strictly"),
    (1, {"time_s": 10}, "simulation times must increase strictly"),
    (2, {"completed_tasks": 0}, "completed_tasks decreased"),
])
def test_malformed_frames_identify_frame_and_problem(tmp_path, frames, index, patch, error):
    frames[index].update(patch)
    bag = write_bag(tmp_path / "bad", frames)
    with pytest.raises(BagError, match=rf"frame {index + 1} at bag stamp \d+: .*{error}"):
        load_bag(bag)


def test_cli_rejects_missing_initial_bounds_without_writing_output(tmp_path, frames):
    del frames[0]["no_fly_zones"]
    bag = write_bag(tmp_path / "bad", frames)
    out = tmp_path / "output"
    result = subprocess.run([sys.executable, "-m", "fieldfleet_analysis", str(bag), "--output", str(out)],
                            capture_output=True, text=True)
    assert result.returncode == 1 and "missing 'no_fly_zones'" in result.stderr
    assert not out.exists()


def test_duplicate_bag_timestamps_are_rejected(tmp_path, frames):
    bag = write_bag(tmp_path / "bad", frames, stamps=[1, 2, 2, 4])
    with pytest.raises(BagError, match="bag timestamps must increase strictly"):
        load_bag(bag)


def test_missing_poses_break_paths_and_leave_crash_location_unknown(tmp_path, frames):
    frames[1]["drones"] = []
    frames[2]["drones"] = frames[2]["drones"][:1]
    run = load_bag(write_bag(tmp_path / "bag", frames))
    result = summarize(run)
    assert result.drones[0].path_length_m == 5
    assert result.drones[1].path_length_m == 0
    assert result.drones[1].failed and not result.crash_positions
    assert any("no pose at its first reported failure" in warning for warning in result.warnings)


def test_empty_fleet_and_zero_total_as_unavailable(tmp_path, frames):
    first = frames[0]
    first.update({"drones": [], "completed_tasks": 0, "total_tasks": 0, "min_separation_m": None})
    run = load_bag(write_bag(tmp_path / "bag", [first]))
    result = write_outputs(run, tmp_path / "output")
    assert result.run.path_length_m is None and result.run.min_separation_m is None
    assert result.run.completion_pct is None and not result.drones
    assert "No drone positions were logged." in result.warnings
