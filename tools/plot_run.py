"""Render one EV3 mission log as a PNG using desktop Matplotlib."""

import argparse
from dataclasses import replace
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import LineCollection
from matplotlib.colors import ListedColormap, Normalize
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle

if __package__:
    from .run_log import DEFAULT_PLOW_WIDTH_MM, plow_width, read_run, swept_grid
else:
    from run_log import DEFAULT_PLOW_WIDTH_MM, plow_width, read_run, swept_grid


MILESTONES = {
    "CAPTURE": ("Capture", "^", "#137757", (-7, 9)),
    "LOSS": ("Loss", "X", "#b94620", (-9, -15)),
    "RECOVER": ("Recover", "D", "#704ca6", (7, -15)),
    "DELIVERED": ("Delivered", "s", "#105886", (-9, -17)),
}

BEFORE_LOCALISATION = "before localisation (frame not yet aligned)"


def split_path(run):
    """Use timestamped success, since buffered poses follow the first ARENA line."""
    if run.alignment_ms is None:
        if run.localization_attempted or run.arena is None:
            return run, None
        # Older arena logs may contain no timestamped localization diagnostics.
        return None, run

    def portion(before):
        def belongs(point):
            return (point[0] < run.alignment_ms) == before

        return replace(
            run,
            arena=None if before else run.arena,
            lanes=[] if before else run.lanes,
            marker=None if before else run.marker,
            poses=[pose for pose in run.poses if belongs(pose)],
            events={kind: [point for point in points if belongs(point)]
                    for kind, points in run.events.items()},
        )

    return portion(True), portion(False)


def plot_bounds(run, width_mm):
    points = [(x, y) for _, x, y in run.poses]
    points.extend((x, y) for events in run.events.values() for _, x, y in events)
    if run.marker:
        points.append(run.marker)
    if run.arena:
        xmin, ymin, xmax, ymax = run.arena
        points.extend(((xmin, ymin), (xmax, ymax)))
    for x0, y0, x1, y1 in run.lanes:
        points.extend(((x0, y0), (x1, y1)))
    if not points:
        points.append((0, 0))
    xs, ys = zip(*points)
    margin = max(max(xs) - min(xs), max(ys) - min(ys)) * 0.06
    if run.arena is None:
        margin += width_mm / 2
    margin = max(10, margin)
    return min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin


def set_map_axes(ax, run, width_mm):
    xmin, ymin, xmax, ymax = plot_bounds(run, width_mm)
    ax.set(xlabel="X (mm)", ylabel="Y (mm)", xlim=(xmin, xmax), ylim=(ymin, ymax))
    ax.set_aspect("equal")
    ax.set_facecolor("#fafbfc")
    ax.set_axisbelow(True)
    ax.grid(color="#e3e7ed", linewidth=0.7)
    return xmin, ymin, xmax, ymax


def plot_unaligned(ax, run, width_mm):
    set_map_axes(ax, replace(run, arena=None, lanes=[], marker=None), width_mm)
    ax.set(xlabel="Pre-alignment X (mm)", ylabel="Pre-alignment Y (mm)")
    if run.poses:
        _, xs, ys = zip(*run.poses)
        line, = ax.plot(
            xs, ys, linestyle="--", color="#aeb5bf", linewidth=2.2,
            marker="." if len(xs) == 1 else None, label=BEFORE_LOCALISATION,
        )
        ax.legend(handles=[line], loc="upper center", bbox_to_anchor=(0.5, -0.10),
                  fontsize=8)
    plot_events(ax, run.events)


def plot_run(run, output, width_mm=DEFAULT_PLOW_WIDTH_MM):
    unaligned, aligned = split_path(run)
    show_both = aligned is not None and unaligned is not None and (
        unaligned.poses or any(unaligned.events.values())
    )
    fig = Figure(figsize=(12, 7) if show_both else (9, 7), layout="constrained")
    fig.get_layout_engine().set(w_pad=0.12, h_pad=0.12)
    FigureCanvasAgg(fig)
    if show_both:
        ax, before_ax = fig.subplots(1, 2, gridspec_kw={"width_ratios": [2, 1]})
        plot_unaligned(before_ax, unaligned, width_mm)
    else:
        ax = fig.subplots()
    if aligned is None:
        plot_unaligned(ax, unaligned, width_mm)
    else:
        plot_aligned(fig, ax, aligned, width_mm)

    elapsed = f"{run.end_ms / 1000:.2f} s" if run.end_ms is not None else "Time unavailable"
    outcome = "Reported delivery" if run.outcome == "delivered" else run.outcome
    ax.set_title(f"{outcome} · {elapsed}", loc="left", fontsize=17, weight="bold", pad=12)
    fig.savefig(output, format="png", dpi=160)


def plot_aligned(fig, ax, run, width_mm):
    xmin, ymin, xmax, ymax = set_map_axes(ax, run, width_mm)
    handles = []

    if run.poses:
        left, bottom, right, top = run.arena or (xmin, ymin, xmax, ymax)
        grid = swept_grid(run.poses, (left, bottom, right, top), width_mm)
        ax.imshow(
            grid, extent=(left, right, bottom, top), origin="lower",
            cmap=ListedColormap([(0, 0, 0, 0), (0.20, 0.65, 0.61, 0.28)]),
            vmin=0, vmax=1, interpolation="nearest", zorder=1,
        )
        handles.append(Patch(facecolor=(0.20, 0.65, 0.61, 0.28), label="Swept coverage"))

    if run.arena:
        left, bottom, right, top = run.arena
        arena = Rectangle(
            (left, bottom), right - left, top - bottom,
            fill=False, edgecolor="#263750", linewidth=1.4, label="Arena", zorder=2,
        )
        ax.add_patch(arena)
        handles.append(arena)

    for x0, y0, x1, y1 in run.lanes:
        ax.plot((x0, x1), (y0, y1), "--", color="#697788", linewidth=1, zorder=2)
    if run.lanes:
        handles.append(Line2D([], [], linestyle="--", color="#697788", label="Planned lanes"))

    if run.poses:
        times, xs, ys = zip(*run.poses)
        points = list(zip(xs, ys))
        norm = Normalize(0, max(run.end_ms / 1000, 0.001))
        if len(points) > 1:
            path = LineCollection(
                list(zip(points, points[1:])), cmap="viridis", norm=norm,
                linewidths=2.8, capstyle="round", zorder=3,
            )
            path.set_array([(a + b) / 2000 for a, b in zip(times, times[1:])])
            ax.add_collection(path)
        else:
            path = ax.scatter(xs, ys, c=[times[0] / 1000], cmap="viridis", norm=norm, zorder=3)
        fig.colorbar(path, ax=ax, label="Elapsed time (s)", shrink=0.72, pad=0.03)

    red = plot_events(ax, run.events)
    if red is not None:
        handles.append(red)
    if run.marker:
        handles.append(ax.scatter(
            *run.marker, marker="*", s=220, color="#efad30", edgecolors="#694e23",
            linewidths=0.8, label="Marker estimate", zorder=4,
        ))

    if handles:
        ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.10), ncol=3)


def plot_events(ax, events):
    red = None
    if events["RED"]:
        _, xs, ys = zip(*events["RED"])
        red = ax.scatter(
            xs, ys, s=24, color="#d22f49", edgecolors="white", linewidths=0.6,
            label="Red hit", zorder=4,
        )
    for kind, (label, marker, color, offset) in MILESTONES.items():
        for _, x, y in events[kind]:
            ax.scatter(x, y, marker=marker, s=62, color=color, edgecolors="white", zorder=5)
            ax.annotate(
                label, (x, y), xytext=offset, textcoords="offset points",
                ha="left" if offset[0] > 0 else "right",
                color=color, fontsize=9, weight="semibold", zorder=6,
                bbox={"facecolor": "#fafbfc", "edgecolor": "none", "alpha": 0.85, "pad": 1.5},
            )
    return red


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("-o", "--output", type=Path, help="PNG path (default: log name with .png)")
    parser.add_argument("--plow-width-mm", type=plow_width, default=DEFAULT_PLOW_WIDTH_MM)
    args = parser.parse_args()
    output = args.output or args.log.with_suffix(".png")
    if output.resolve() == args.log.resolve():
        parser.error("output path must differ from the input log")
    try:
        plot_run(read_run(args.log), output, args.plow_width_mm)
    except OSError as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
