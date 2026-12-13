"""Write an analysis bundle suitable for review or batch processing."""

import csv
from importlib.metadata import version
from pathlib import Path
from tempfile import TemporaryDirectory

from .bag import SCHEMA_VERSION, TOPIC, Run
from .metrics import Analysis, summarize
from .plot import draw_trajectories

OUTPUT_NAMES = ("trajectories.png", "summary.csv", "events.csv", "report.md")
SUMMARY_FIELDS = (
    "scope", "scenario", "seed", "drone_id", "samples", "path_length_m",
    "completed_tasks", "total_tasks", "completion_pct", "observed_tasks",
    "assignment_coverage_pct", "failed_drones", "reassignments", "min_separation_m", "elapsed_s",
)
EVENT_FIELDS = ("scenario", "seed", "tick", "time_s", "bag_stamp_ns", "kind", "drone_id", "detail")


def _write_csv(path: Path, fields: tuple[str, ...], rows: list[dict]) -> None:
    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _write_tables(directory: Path, run: Run, analysis: Analysis) -> None:
    first = run.frames[0]
    ids = {"scenario": first.scenario, "seed": first.seed}
    metrics = analysis.run
    summary = [{
        **ids,
        "scope": "run",
        "samples": len(run.frames),
        "path_length_m": metrics.path_length_m,
        "completed_tasks": metrics.completed_tasks,
        "total_tasks": metrics.total_tasks,
        "completion_pct": metrics.completion_pct,
        "failed_drones": metrics.failed_drones,
        "reassignments": metrics.reassignments,
        "min_separation_m": metrics.min_separation_m,
        "elapsed_s": metrics.elapsed_s,
    }]
    for drone in analysis.drones:
        summary.append({
            **ids,
            "scope": "drone",
            "drone_id": drone.drone_id,
            "samples": drone.pose_samples,
            "path_length_m": drone.path_length_m,
            "total_tasks": metrics.total_tasks,
            "observed_tasks": drone.observed_tasks,
            "assignment_coverage_pct": drone.assignment_coverage_pct,
            "failed_drones": int(drone.failed),
            "reassignments": drone.reassignments,
            "min_separation_m": drone.min_separation_m,
            "elapsed_s": drone.elapsed_s,
        })
    _write_csv(directory / "summary.csv", SUMMARY_FIELDS, summary)
    _write_csv(directory / "events.csv", EVENT_FIELDS, [
        {
            **ids,
            "tick": entry.tick,
            "time_s": entry.time_s,
            "bag_stamp_ns": entry.bag_stamp_ns,
            "kind": entry.event.kind,
            "drone_id": entry.event.drone_id,
            "detail": entry.event.detail,
        }
        for entry in analysis.events
    ])


def _number(value: int | float | None, suffix: str = "") -> str:
    if value is None:
        return "—"
    if isinstance(value, int):
        return f"{value}{suffix}"
    if 0 < abs(value) < 0.01:
        return f"{value:.3g}{suffix}"
    return f"{value:.2f}{suffix}"


MARKDOWN_ESCAPES = str.maketrans({char: f"&#{ord(char)};" for char in r"&<>|\`*_[]~!#"})


def _text(value: str) -> str:
    return " ".join(value.split()).translate(MARKDOWN_ESCAPES)


def _write_report(path: Path, run: Run, analysis: Analysis) -> None:
    first, last = run.frames[0], run.frames[-1]
    metrics = analysis.run
    lines = [
        "# FieldFleet run report", "",
        f"**Scenario** {_text(first.scenario)} · **Seed** `{first.seed}` · **Schema** `{SCHEMA_VERSION}`",
        "", "![Plan-view plot of the logged trajectories](trajectories.png)", "",
        "## Fleet results", "",
        "| Frames | Elapsed (s) | Path (m) | Tasks complete | Completion | Failed drones | Reassignments | Logged minimum separation (m) |",
        "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        "| " + " | ".join((
            str(len(run.frames)), _number(metrics.elapsed_s), _number(metrics.path_length_m),
            f"{metrics.completed_tasks} / {metrics.total_tasks}", _number(metrics.completion_pct, "%"),
            str(metrics.failed_drones), str(metrics.reassignments), _number(metrics.min_separation_m),
        )) + " |", "",
        f"The fleet minimum uses {metrics.separation_samples} non-null separation values.", "",
        "## Per-drone results", "",
    ]
    if analysis.drones:
        lines.extend((
            "| Drone | Pose samples | Elapsed (s) | Path (m) | Observed tasks | Assignment coverage | Failed | Reassignments | Sampled minimum separation (m) |",
            "| ---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | ---: |",
        ))
        for drone in analysis.drones:
            lines.append("| " + " | ".join((
                str(drone.drone_id), str(drone.pose_samples), _number(drone.elapsed_s),
                _number(drone.path_length_m), _number(drone.observed_tasks),
                _number(drone.assignment_coverage_pct, "%"), "Yes" if drone.failed else "No",
                str(drone.reassignments), _number(drone.min_separation_m),
            )) + " |")
    else:
        lines.append("No drone IDs were logged.")
    lines.extend(("", "## Event timeline", ""))
    if analysis.events:
        lines.extend(("| Tick | Sim time (s) | Kind | Drone | Detail |", "| ---: | ---: | --- | ---: | --- |"))
        for entry in analysis.events:
            event = entry.event
            lines.append(
                f"| {entry.tick} | {entry.time_s:g} | {_text(event.kind)} | "
                f"{_number(event.drone_id)} | {_text(event.detail)} |"
            )
    else:
        lines.append("No events were logged.")
    lines.extend(("", "## Data notes", ""))
    lines.extend(f"- {warning}" for warning in analysis.warnings)
    lines.extend((
        "- Path length sums 3D chords between consecutive frames with poses. Fleet path length sums drone paths.",
        "- Per-drone elapsed time runs from the first pose to the first failure or last pose. A missing pose breaks the track.",
        "- Assignment coverage divides a drone's distinct sampled task IDs by the final fleet task total. Fleet completion uses the final cumulative completed count.",
        "- Drone separation uses 3D distances to peers at sampled ticks before their first failures. Unsampled encounters are outside the measurement.",
        "- An em dash indicates a metric with no value. The CSV represents it as an empty cell.",
        "", "## Reproduction", "",
        f"- Analyzer `fieldfleet-analysis {version('fieldfleet-analysis')}`",
        f"- Topic `{TOPIC}`",
        f"- Tick range `{first.tick}` to `{last.tick}`",
        f"- Simulation time range `{first.time_s}` to `{last.time_s}` seconds",
        f"- Bag timestamp range `{first.bag_stamp_ns}` to `{last.bag_stamp_ns}` nanoseconds",
        f"- Frame stream SHA-256 `{run.stream_sha256}`",
        "- Run `python -m fieldfleet_analysis BAG_DIR --output OUT_DIR` against the same bag.",
        "", "[Summary CSV](summary.csv) · [Events CSV](events.csv)", "",
    ))
    path.write_text("\n".join(lines), encoding="utf-8")


def write_outputs(run: Run, output_dir: str | Path) -> Analysis:
    """Analyze a validated run, write the four artifacts, and return its metrics."""
    analysis = summarize(run)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    for name in OUTPUT_NAMES:
        if (output_dir / name).is_dir():
            raise IsADirectoryError(f"{output_dir / name} is a directory")
    with TemporaryDirectory(prefix=".fieldfleet-", dir=output_dir) as scratch:
        staging = Path(scratch)
        draw_trajectories(run, analysis, staging / "trajectories.png")
        _write_tables(staging, run, analysis)
        _write_report(staging / "report.md", run, analysis)
        for name in OUTPUT_NAMES:
            (staging / name).replace(output_dir / name)
    return analysis
