# FieldFleet Analysis

FieldFleet Analysis turns a ROS 2 bag from a simulated land survey into a trajectory plot, CSV metrics, and a Markdown report. The bundled synthetic example records **5 of 6 tasks complete**, **one vehicle failure**, **one reassignment**, and a **6 m minimum sampled separation** over 24 simulated seconds.

Watch the same recorded poses, task counts, and failure events that the analyzer reads from the seed-42 ROS 2 bag.

![Animated 3D replay of the seed-42 FieldFleet survey: drone 1 fails at 10 seconds, drone 0 takes over three tasks, and both survivors land at 33 seconds with nine of nine cells surveyed.](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.webp)

**[Watch the full 1080p replay (MP4)](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.mp4)**

![Synthetic survey trajectories in local east and north metres, with three vehicle paths, a crash marker, and a hatched no-fly rectangle](docs/trajectories.png)

The analyzer runs offline and reads the bag directory directly. Use the [integrated FieldFleet scenarios](https://github.com/SungHyunC/fieldfleet-scenarios) to generate bags from the simulation, or use the deterministic fixture below to exercise the reporting pipeline on its own.

## Quick start

Install Python 3.11 or newer. These commands use a virtual environment in a clean checkout.

```sh
git clone https://github.com/SungHyunC/fieldfleet-analysis.git
cd fieldfleet-analysis
python -m venv .venv
source .venv/bin/activate
python -m pip install '.[test]'
python -m fieldfleet_analysis.demo demo-output/demo-bag
python -m fieldfleet_analysis demo-output/demo-bag --output demo-output/results
python -m pytest -q
```

In PowerShell, use `.\.venv\Scripts\Activate.ps1` for the activation step. You can also run the Python commands directly with `.\.venv\Scripts\python.exe`.

The generator needs a new bag directory. It writes `metadata.yaml` and a SQLite `.db3` file. The analyzer then prints the four artifact names and their destination. Open `demo-output/results/report.md` for the plot, results tables, event timeline, and reproduction identifiers. The run row in `summary.csv` records 13 frames, 227.70 m of observed fleet path, 83.33% completion, and 24.00 s elapsed. The preview above is the `trajectories.png` produced by the same command.

For package development, build and validate both distributions locally.

```sh
python -m pip install build twine
python -m build
python -m twine check dist/*
```

The [GitHub Actions workflow](.github/workflows/ci.yml) builds the distributions on Python 3.11 and 3.12, runs the tests against the installed wheel, and runs the demo CLI. Tests cover SQLite3 and CDR round trips, a hand-calculated 3D fixture, timeline and PNG output, missing poses, invalid frames, and missing topics.

## Analyze your own bag

```sh
python -m fieldfleet_analysis BAG_DIR --output OUT_DIR
```

Pass the directory containing `metadata.yaml`, including the SQLite files it references. The [frame contract](docs/frame-contract.md) specifies the producer's topic, message type, and payload. The CLI exits with status `1` for unreadable bags, missing topics, empty streams, or invalid frames. For valid runs, a missing metric appears as an empty CSV value and an em dash in the report. Data notes identify limitations such as unlocated failures and missing pose samples.

| Artifact | Contents |
| --- | --- |
| `trajectories.png` | Equal-scale plan view with sampled tracks, start and end markers, a failure marker when its pose is available, and logged no-fly bounds |
| `summary.csv` | One `run` row followed by the `drone` rows, with metric scope and units in the column names |
| `events.csv` | Events in frame order with simulation time, tick, bag timestamp, and optional drone ID |
| `report.md` | Results tables, event timeline, data notes, scenario, seed, schema, analyzer version, and frame-stream SHA-256 |

The installed `fieldfleet-analysis` command is an alias for the module invocation. The Python API returns the same metrics used to build the report.

```python
from fieldfleet_analysis import load_bag, summarize, write_outputs

run = load_bag("demo-output/demo-bag")
print(summarize(run).run.completed_tasks)  # 5
analysis = write_outputs(run, "demo-output/library-results")
print(analysis.run.min_separation_m)  # 6.0
```

## Metric definitions and limits

- **Path and elapsed time.** Path length sums 3D straight-line distances between consecutive logged poses and breaks the track at a missing pose. Each drone's window ends at its first reported failure or last pose. The fleet path is the sum of those lengths, and fleet elapsed time is the final simulation time minus the first.
- **Coverage.** Fleet completion is the final cumulative completed count divided by the final total. Drone assignment coverage is the number of distinct non-null task IDs observed for the drone in its metric window divided by the same total. The same task can appear for multiple drones. The v1 payload carries a fleet completion counter, so individual completions cannot be attributed directly.
- **Failures and reassignments.** A failed flag or a crash event with a drone ID marks one failed drone. Every logged reassignment event increments the fleet count, and events with an ID also increment that drone's count.
- **Separation.** The fleet minimum uses the producer's non-null `min_separation_m` values. Per-drone minima are computed from recorded 3D poses of peers prior to their first observed failure. The producer may use additional state when determining which vehicles are active. Sampling can miss closer encounters and curved motion between frames.
- **Scope.** This tool analyzes one scenario and seed per bag. It holds the run in memory and compares pose pairs at each sample. The plot shows sampled geometry and recorded bounds. Intersection checks and no-fly compliance are outside the reported metrics.
