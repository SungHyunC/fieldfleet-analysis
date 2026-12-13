"""Headless, equal-scale plan view of the sampled trajectories."""

from pathlib import Path

from matplotlib import colormaps
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

from .bag import Run
from .metrics import Analysis

INK = "#192b37"
MUTED = "#475d6b"
PAPER = "#f7fafb"
PATH_COLORS = ("#0077a4", "#b75a10", "#138566", "#8550a2", "#be3f78", "#66652e")
FAILURE_COLOR = "#aa2942"
ZONE_COLOR = "#a697a2"


def draw_trajectories(run: Run, analysis: Analysis, png_path: str | Path) -> None:
    """Render the plan view to a PNG without a display or GUI toolkit."""
    first = run.frames[0]
    plotted = {drone_id: segments for drone_id, segments in analysis.tracks.items() if segments}
    height = max(6.6, 4.0 + 0.23 * len(plotted))
    fig = Figure(figsize=(10.4, height), facecolor=PAPER)
    FigureCanvasAgg(fig)
    ax = fig.add_axes((0.105, 0.14, 0.62, 0.65), facecolor="white")
    key = fig.add_axes((0.75, 0.12, 0.23, 0.69), frame_on=False)
    key.set_axis_off()

    run_metrics = analysis.run
    fig.text(0.072, 0.925, "Survey trajectories", fontsize=25, color=INK, weight="bold")
    label = " ".join(first.scenario.split())
    if len(label) > 55:
        label = label[:52] + "..."
    fig.text(0.074, 0.865, f"{label}  /  seed {first.seed}  /  {len(run.frames)} frames",
             fontsize=11, color=MUTED, parse_math=False)
    fig.text(0.074, 0.058, "Local Cartesian coordinates · plan view · sampled positions",
             fontsize=9, color=MUTED)

    for zone in analysis.no_fly_zones:
        ax.add_patch(Rectangle(
            (zone.xmin_m, zone.ymin_m), zone.xmax_m - zone.xmin_m, zone.ymax_m - zone.ymin_m,
            facecolor="#eee7eb", edgecolor=ZONE_COLOR, hatch="////", lw=1.0, zorder=1,
        ))

    colors = PATH_COLORS
    if len(plotted) > len(colors):
        colors = colormaps["turbo"].resampled(len(plotted)).colors
    drone_keys = []
    for (drone_id, segments), color in zip(plotted.items(), colors):
        for segment in segments:
            xs = [drone.position_m[0] for drone in segment]
            ys = [drone.position_m[1] for drone in segment]
            ax.plot(xs, ys, color=color, lw=2.25, marker=".", ms=3.0, zorder=3)
        x, y, _ = segments[0][0].position_m
        ax.plot(x, y, "o", ms=9, mfc="white", mec=color, mew=1.8, zorder=5)
        x, y, _ = segments[-1][-1].position_m
        ax.plot(x, y, "s", ms=5, mfc=color, mec="white", mew=0.8, zorder=6)
        drone_keys.append(Line2D([], [], color=color, lw=2.4, label=f"Drone {drone_id}"))

    for x, y, _ in analysis.crash_positions.values():
        ax.plot(x, y, marker="X", ms=11, mfc=FAILURE_COLOR, mec="white", mew=0.8, zorder=7)

    ax.set(xlabel="East, x (m)", ylabel="North, y (m)", aspect="equal")
    ax.xaxis.label.set_color(INK)
    ax.yaxis.label.set_color(INK)
    ax.tick_params(colors=MUTED, length=3, labelsize=9)
    ax.set_axisbelow(True)
    ax.grid(color="#e7eef1", linewidth=0.8)
    for spine in ax.spines.values():
        spine.set_color("#c5d3da")
    ax.autoscale_view()
    ax.margins(0.09)
    if not plotted:
        ax.text(0.5, 0.5, "No drone positions logged", transform=ax.transAxes,
                ha="center", color=MUTED, bbox={"facecolor": "white", "edgecolor": "none"})

    key.text(0.0, 0.97, "Run summary", color=INK, weight="bold", fontsize=12, va="top")
    key.text(0.0, 0.89, f"{run_metrics.completed_tasks} / {run_metrics.total_tasks} tasks complete",
             color=MUTED, fontsize=10, va="top")
    key.text(0.0, 0.83, f"{run_metrics.failed_drones} failed · {run_metrics.reassignments} reassignments",
             color=MUTED, fontsize=10, va="top")
    key.text(0.0, 0.77, f"{run_metrics.elapsed_s:.2f} s elapsed", color=MUTED, fontsize=10, va="top")
    marks = [
        Line2D([], [], color=MUTED, lw=0, marker="o", mfc="white", label="Start"),
        Line2D([], [], color=MUTED, lw=0, marker="s", label="End"),
        Line2D([], [], color=FAILURE_COLOR, lw=0, marker="X", label="Crash / failure"),
        Rectangle((0, 0), 1, 1, facecolor="#eee7eb", edgecolor=ZONE_COLOR,
                  hatch="////", label="No-fly bounds"),
    ]
    legend = key.legend(handles=drone_keys + marks, loc="upper left", bbox_to_anchor=(0, 0.69),
                        borderaxespad=0, frameon=False, labelcolor=INK, fontsize=9, labelspacing=0.75)
    legend.set_zorder(10)
    fig.savefig(png_path, dpi=165, facecolor=PAPER)
