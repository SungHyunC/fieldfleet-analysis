# FieldFleet telemetry contract v1

Write a ROS 2 bag using SQLite3 storage. Publish one `std_msgs/msg/String` with CDR serialization to `/fieldfleet/frames` per sampled tick. Its `data` field is a JSON object for the whole fleet. Close the writer before analyzing the bag so its metadata and database are complete.

All ticks, `time_s` values, and bag timestamps increase strictly. The bag timestamps are integer nanoseconds. They may use an independent time origin. The analyzer uses `time_s` for elapsed simulation time. Tick gaps are compatible with sampling. Use the same `scenario` and `seed` in every message, keep `completed_tasks` cumulative, and include `no_fly_zones` on the first frame. IDs are zero-based. Coordinates are local Cartesian metres with +x east, +y north, and +z up.

This is a complete first-frame example. Subsequent frames can omit `no_fly_zones`.

```json
{
  "schema_version": 1,
  "scenario": "synthetic_grid",
  "seed": 42,
  "tick": 0,
  "time_s": 0.0,
  "drones": [
    {"id": 0, "x_m": 2.0, "y_m": 1.0, "z_m": 6.0, "state": "survey", "failed": false, "task_id": 0}
  ],
  "completed_tasks": 0,
  "total_tasks": 1,
  "min_separation_m": null,
  "events": [
    {"kind": "transition", "drone_id": 0, "detail": "Started the synthetic survey."}
  ],
  "no_fly_zones": [
    {"xmin_m": 8.0, "ymin_m": 4.0, "xmax_m": 12.0, "ymax_m": 9.0}
  ]
}
```

| Field | Meaning |
| --- | --- |
| `schema_version`, `scenario`, `seed` | Integer `1`, scenario string, and integer seed |
| `tick`, `time_s` | Non-negative integer sample tick and finite simulation time in seconds |
| `drones` | Array of unique integer IDs with finite `x_m`, `y_m`, and `z_m`, string `state`, boolean `failed`, and integer or null `task_id` |
| `completed_tasks`, `total_tasks` | Non-negative integers for cumulative completions and total mission tasks at the sample |
| `min_separation_m` | Finite non-negative separation in metres, or null when fewer than two vehicles are active |
| `events` | Array of objects with lowercase string `kind`, integer or null `drone_id`, and string `detail`. Standard kinds include `crash`, `reassignment`, `separation`, and `transition`. Use an empty array for a frame without events. |
| `no_fly_zones` | Array of finite numeric, axis-aligned bounds with positive width and height. Use an empty array for a run without bounds. |

Additional fields are permitted. Keep drone IDs stable throughout the run and attach events to the frame where they occurred. Reassignments with a null drone ID contribute to the fleet count only. If a crash event has an ID and the frame also contains that drone's pose, the analyzer can mark the failure location on the plot.

## Producer and consumer check

The [demo generator](../src/fieldfleet_analysis/demo.py) writes and closes a real bag using `rosbags`. Use its `Writer` and `serialize_cdr` calls as a reference. The [round-trip test](../tests/test_analysis.py) reopens the generated bag and checks both the SQLite topic metadata and the decoded results.

Install the analyzer from a checkout with `python -m pip install .`, then run the consumer with `python -m fieldfleet_analysis BAG_DIR --output OUT_DIR`. For a verification script, call `fieldfleet_analysis.load_bag(BAG_DIR)` and inspect `run.frames` or catch `fieldfleet_analysis.BagError`. The stream digest hashes each selected frame's signed 64-bit nanosecond timestamp, unsigned 64-bit CDR byte length, and raw CDR content, in bag read order. Both integers use big-endian encoding.
