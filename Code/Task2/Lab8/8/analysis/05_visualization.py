
"""Lab 8 - Automated experiment visualisation."""

from pathlib import Path
import csv
import json
import sys

import matplotlib

# Support headless Linux environments.
matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np


# =====================================================
# 1. Configuration
# =====================================================

ROOT = Path(__file__).resolve().parents[1]

DATA = ROOT / "results" / "verification"
OUTPUT = ROOT / "results" / "figures"

OUTPUT.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))

from scripts.planning_case import load_case


plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 12,
    "axes.labelsize": 10,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "figure.dpi": 120,
    "savefig.dpi": 300,
    "svg.fonttype": "none",
})

BASELINE = "#94A3B8"
CBS_COLOR = "#2563EB"
ROBOT_A = "#2563EB"
ROBOT_B = "#EA580C"
WAIT_COLOR = "#EAB308"
PARKED_COLOR = "#E2E8F0"
UNSAFE = "#DC2626"

METHODS = ["Independent A*", "CBS"]

generated = []


# =====================================================
# 2. Load experimental data
# =====================================================

print("=" * 60)
print("LAB 8 VISUALIZATION V1.0")
print("=" * 60)


def read_csv(filename):

    with (DATA / filename).open(
        encoding="utf-8"
    ) as file:

        return list(csv.DictReader(file))


summary = json.loads(
    (DATA / "04_performance_summary.json")
    .read_text(encoding="utf-8")
)

metrics = {
    item["method"]: item
    for item in summary["path_metrics"]
}

paths = summary["paths"]

required = summary["required_separation_m"]

timeline = read_csv(
    "04_safety_comparison.csv"
)

runtime = read_csv(
    "04_runtime_samples.csv"
)

case = load_case()

grid = case.grid

print("PASS: Experiment data loaded")

assert set(metrics) == set(METHODS)

assert metrics["CBS"]["safety_status"] == "PASS"

assert len(runtime) == 2 * summary["repeats"]

print("PASS: Experiment data integrity")


# =====================================================
# 3. Figure export helper
# =====================================================

def save_figure(fig, name):

    fig.tight_layout()

    for extension in ("png", "svg"):

        destination = (
            OUTPUT / f"{name}.{extension}"
        )

        fig.savefig(
            destination,
            bbox_inches="tight",
            facecolor="white",
        )

        generated.append(destination)

        print(f"Saved: {destination.name}")

    plt.close(fig)


# =====================================================
# 4. Fig01 - Actual map and path comparison
# =====================================================

map_data = np.array([
    [
        0 if grid.passable((x, y)) else 1
        for x in range(grid.width)
    ]
    for y in range(grid.height)
])

fig, axes = plt.subplots(
    1, 2,
    figsize=(12, 6),
)

for ax, method in zip(axes, METHODS):

    ax.imshow(
        map_data,
        origin="lower",
        cmap="Greys",
        vmin=0,
        vmax=1.5,
        interpolation="nearest",
    )

    for agent, path in sorted(
        paths[method].items()
    ):

        color = (
            ROBOT_A if agent == "A"
            else ROBOT_B
        )

        coordinates = np.asarray(path)

        ax.plot(
            coordinates[:, 0],
            coordinates[:, 1],
            color=color,
            linewidth=2,
            marker="o",
            markersize=3,
            label=f"Robot {agent}",
        )

        # Start marker
        ax.scatter(
            *path[0],
            s=100,
            marker="o",
            facecolors="white",
            edgecolors=color,
            linewidths=2,
            zorder=5,
        )

        # Goal marker
        ax.scatter(
            *path[-1],
            s=100,
            marker="s",
            facecolors="none",
            edgecolors=color,
            linewidths=2,
            zorder=5,
        )

        # Waiting positions
        for p0, p1 in zip(path, path[1:]):

            if p0 == p1:

                ax.scatter(
                    *p0,
                    s=120,
                    marker="D",
                    color=WAIT_COLOR,
                    edgecolor="black",
                    zorder=6,
                )

    # Highlight the first baseline vertex conflict.
    if method == "Independent A*":

        conflict_step = metrics[method][
            "minimum_separation_step"
        ]

        positions = [
            path[min(conflict_step, len(path) - 1)]
            for path in paths[method].values()
        ]

        if len(positions) == 2:

            if positions[0] == positions[1]:

                ax.scatter(
                    *positions[0],
                    marker="X",
                    color=UNSAFE,
                    s=180,
                    zorder=8,
                    label="Collision",
                )

    ax.set_title(method)

    ax.set_xlabel("Grid column")
    ax.set_ylabel("Grid row")

    ax.set_xticks(
        range(0, grid.width, 2)
    )

    ax.set_yticks(
        range(0, grid.height, 2)
    )

    ax.set_aspect("equal")
    ax.legend(loc="upper right", fontsize=8)

fig.suptitle(
    "Independent A* versus CBS: Spatial Paths"
)

save_figure(
    fig,
    "Fig01_Path_Comparison",
)


# =====================================================
# 5. Fig02 - Path cost comparison
# =====================================================

fig, ax = plt.subplots(figsize=(8, 5))

keys = [
    "total_cost",
    "makespan",
    "total_moves",
    "total_waits",
]

labels = [
    "Sum of costs",
    "Makespan",
    "Moves",
    "Waits",
]

x = np.arange(len(keys))

width = 0.34

for i, method in enumerate(METHODS):

    values = [
        metrics[method][key]
        for key in keys
    ]

    bars = ax.bar(
        x + (i - 0.5) * width,
        values,
        width,
        color=BASELINE if i == 0 else CBS_COLOR,
        label=method,
    )

    ax.bar_label(bars, padding=3)

ax.set_xticks(x, labels)
ax.set_ylabel("Logical steps")
ax.set_title("Path Cost and Schedule Comparison")
ax.set_ylim(
    0,
    max(metrics[m]["total_cost"] for m in METHODS)
    * 1.2,
)

ax.legend()
ax.grid(axis="y", alpha=0.2)

save_figure(
    fig,
    "Fig02_Cost_Comparison",
)


# =====================================================
# 6. Fig03 - Motion schedule
# =====================================================

fig, ax = plt.subplots(figsize=(11, 4.5))

max_step = max(
    metrics[m]["makespan"]
    for m in METHODS
)

row_labels = []

row_index = 0

for method in METHODS:

    for agent, path in sorted(
        paths[method].items()
    ):

        row_labels.append(
            f"{method} / Robot {agent}"
        )

        for step in range(1, max_step + 1):

            if step >= len(path):

                color = PARKED_COLOR

            elif path[step] == path[step - 1]:

                color = WAIT_COLOR

            else:

                color = (
                    ROBOT_A if agent == "A"
                    else ROBOT_B
                )

            ax.barh(
                row_index,
                1,
                left=step - 1,
                height=0.65,
                color=color,
                edgecolor="white",
            )

        row_index += 1

ax.set_yticks(
    range(len(row_labels)),
    row_labels,
)

ax.set_xticks(
    range(max_step + 1)
)

ax.set_xlabel("Logical time step")
ax.set_title("Robot Motion and Waiting Schedule")

ax.invert_yaxis()
ax.grid(axis="x", alpha=0.2)

ax.legend(
    handles=[
        Patch(color=ROBOT_A, label="Robot A moving"),
        Patch(color=ROBOT_B, label="Robot B moving"),
        Patch(color=WAIT_COLOR, label="Waiting"),
        Patch(color=PARKED_COLOR, label="Parked"),
    ],
    loc="upper center",
    bbox_to_anchor=(0.5, -0.18),
    ncol=4,
)

save_figure(
    fig,
    "Fig03_Motion_Schedule",
)


# =====================================================
# 7. Fig04 - Continuous safety timeline
# =====================================================

fig, ax = plt.subplots(figsize=(9, 5))

for method in METHODS:

    rows = [
        row for row in timeline
        if row["method"] == method
    ]

    steps = [
        int(row["step"])
        for row in rows
    ]

    distances = [
        float(row["minimum_distance_m"])
        for row in rows
    ]

    ax.plot(
        steps,
        distances,
        marker="o",
        linewidth=2,
        color=(
            BASELINE
            if method == "Independent A*"
            else CBS_COLOR
        ),
        label=method,
    )

ax.axhline(
    required,
    color=UNSAFE,
    linestyle="--",
    label=f"Required separation ({required:.3f} m)",
)

ax.axhspan(
    0,
    required,
    color=UNSAFE,
    alpha=0.07,
)

ax.set_xlabel("Logical time step")
ax.set_ylabel("Minimum separation (m)")
ax.set_title("Continuous Motion Safety Comparison")

ax.set_ylim(bottom=0)
ax.set_xticks(range(max_step + 1))

ax.legend()
ax.grid(alpha=0.2)

save_figure(
    fig,
    "Fig04_Safety_Timeline",
)


# =====================================================
# 8. Fig05 - Conflict statistics
# =====================================================

fig, ax = plt.subplots(figsize=(9, 5))

keys = [
    "vertex_conflicts",
    "edge_conflicts",
    "cross_conflicts",
    "clearance_conflicts",
    "unsafe_pair_intervals",
]

labels = [
    "Vertex",
    "Edge",
    "Cross",
    "Clearance",
    "Unsafe intervals",
]

x = np.arange(len(keys))

for i, method in enumerate(METHODS):

    values = [
        metrics[method][key]
        for key in keys
    ]

    bars = ax.bar(
        x + (i - 0.5) * width,
        values,
        width,
        color=BASELINE if i == 0 else CBS_COLOR,
        label=method,
    )

    ax.bar_label(bars, padding=3)

ax.set_xticks(x, labels)
ax.set_ylabel("Count")
ax.set_title("Conflict and Unsafe Interval Statistics")

ax.set_ylim(
    0,
    max(
        metrics[m][key]
        for m in METHODS
        for key in keys
    ) + 1,
)

ax.yaxis.set_major_locator(
    plt.MaxNLocator(integer=True)
)

ax.legend()
ax.grid(axis="y", alpha=0.2)

save_figure(
    fig,
    "Fig05_Conflict_Comparison",
)


# =====================================================
# 9. Fig06 - Runtime distribution
# =====================================================

samples = {
    method: [
        float(row["runtime_ms"])
        for row in runtime
        if row["method"] == method
    ]
    for method in METHODS
}

fig, axes = plt.subplots(
    1, 2,
    figsize=(10, 5),
)

for ax, method, color in zip(
    axes,
    METHODS,
    [BASELINE, CBS_COLOR],
):

    values = samples[method]

    box = ax.boxplot(
        values,
        patch_artist=True,
        widths=0.4,
        showmeans=True,
    )

    box["boxes"][0].set_facecolor(color)

    ax.set_xticks([1], [method])
    ax.set_ylabel("Runtime (ms)")
    ax.set_title(f"{len(values)} samples")

    ax.grid(axis="y", alpha=0.2)

fig.suptitle(
    "Runtime Distribution (Independent Axis Scales)"
)

save_figure(
    fig,
    "Fig06_Runtime_Distribution",
)


# =====================================================
# 10. Fig07 - Runtime sample sequence
# =====================================================

fig, axes = plt.subplots(
    2, 1,
    figsize=(10, 6),
    sharex=True,
)

for ax, method, color in zip(
    axes,
    METHODS,
    [BASELINE, CBS_COLOR],
):

    values = samples[method]

    runs = np.arange(
        1, len(values) + 1
    )

    mean = np.mean(values)

    ax.plot(
        runs,
        values,
        color=color,
        linewidth=1.1,
    )

    ax.axhline(
        mean,
        color="black",
        linestyle="--",
        linewidth=1,
        label=f"Mean = {mean:.4f} ms",
    )

    ax.set_title(method)
    ax.set_ylabel("Runtime (ms)")

    ax.legend(loc="upper right")
    ax.grid(alpha=0.2)

axes[-1].set_xlabel("Benchmark run")

fig.suptitle(
    "Runtime Stability Across Repeated Runs"
)

save_figure(
    fig,
    "Fig07_Runtime_Samples",
)


# =====================================================
# 11. Fig08 - Minimum safety margin
# =====================================================

fig, ax = plt.subplots(figsize=(7, 5))

margins = [
    metrics[method]["minimum_safety_margin_m"]
    * 1000
    for method in METHODS
]

bars = ax.bar(
    METHODS,
    margins,
    color=[UNSAFE, CBS_COLOR],
    width=0.5,
)

ax.bar_label(
    bars,
    labels=[
        f"{value:+.3f} mm"
        for value in margins
    ],
    padding=5,
)

ax.axhline(
    0,
    color="black",
    linewidth=1,
)

ax.set_ylim(
    min(margins + [0]) - 80,
    max(margins + [0]) + 80,
)

ax.set_ylabel("Minimum safety margin (mm)")
ax.set_title("Minimum Safety Margin Comparison")
ax.grid(axis="y", alpha=0.2)

save_figure(
    fig,
    "Fig08_Safety_Margin",
)


# =====================================================
# 12. Export figure manifest
# =====================================================

manifest = []

for file in generated:

    manifest.append({
        "filename": file.name,
        "size_bytes": file.stat().st_size,
        "status": (
            "PASS"
            if file.stat().st_size > 0
            else "FAIL"
        ),
    })

manifest_file = (
    DATA / "05_figure_manifest.json"
)

manifest_file.write_text(
    json.dumps(manifest, indent=2),
    encoding="utf-8",
)


# =====================================================
# 13. Final verification
# =====================================================

success = (
    len(generated) == 16
    and all(
        item["status"] == "PASS"
        for item in manifest
    )
)

print("\n===== VISUALIZATION SUMMARY =====")

print("Expected figures: 8")
print("Expected files: 16")
print(f"Generated files: {len(generated)}")
print(f"Output directory: {OUTPUT}")
print(f"Manifest: {manifest_file}")

print(
    "\nVISUALIZATION GENERATION: "
    + ("PASS" if success else "FAIL")
)

sys.exit(0 if success else 1)
