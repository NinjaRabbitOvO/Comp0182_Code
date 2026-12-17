
"""
M7.5 Scientific Visualization V1.0

Generate Fig09-Fig22 from existing M7 datasets.

No planner modification.
No planning experiment rerun.
PNG: 300 DPI
SVG: vector graphics
"""

import csv
import json
import math
import hashlib
import importlib

from pathlib import Path
from collections import Counter

import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Patch
from matplotlib.ticker import PercentFormatter


# ============================================================
# 1. Configuration
# ============================================================

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "results" / "m7"
OUT = DATA / "figures"

OUT.mkdir(parents=True, exist_ok=True)

DPI = 300

STATUS_COLORS = {
    "SOLVED": "#27966B",
    "SEARCH_LIMIT": "#D9A441",
    "TIMEOUT": "#C65B55",
    "NO_SOLUTION": "#64748B",
    "ENDPOINT_INFEASIBLE": "#94A3B8",
    "UNSAFE": "#991B1B",
    "ERROR": "#7F1D1D",
}

SCENARIO_COLORS = {
    "C01": "#2878B5",
    "C02": "#27966B",
    "C03": "#E69F00",
    "C04": "#B45B91",
}

SCENARIO_NAMES = {
    "C01": "Official Arena",
    "C02": "Open Swap",
    "C03": "Open Crossing",
    "C04": "Four-way Crossing",
}

BLUE = "#2878B5"
GREEN = "#27966B"
ORANGE = "#E69F00"
RED = "#C65B55"
PURPLE = "#B45B91"
GREY = "#64748B"

GEOMETRIC_THRESHOLDS = [
    0.5 / math.sqrt(2),
    0.5,
    0.5 * math.sqrt(2),
]

OFFICIAL_CLEARANCE = math.sqrt(2) * 0.3

PROTECTED = [
    "exercises/space_time_astar.py",
    "exercises/conflicts.py",
    "exercises/cbs.py",
    "results/schedule.json",
    "results/verification/04_performance_summary.json",
]

manifest = []

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 12,
    "axes.labelsize": 10,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.grid": True,
    "axes.axisbelow": True,
    "grid.alpha": 0.22,
    "grid.linestyle": "--",
    "legend.fontsize": 9,
    "figure.dpi": 120,
    "savefig.dpi": DPI,
    "savefig.facecolor": "white",
    "svg.fonttype": "none",
})


# ============================================================
# 2. General utilities
# ============================================================

def read_csv(filename, expected=None):

    path = DATA / filename

    with path.open(
        newline="",
        encoding="utf-8-sig"
    ) as f:
        rows = list(csv.DictReader(f))

    if expected is not None:
        assert len(rows) == expected, filename

    assert rows, filename

    print(f"PASS: {filename} | {len(rows)} rows")

    return rows


def number(value):

    if value is None or value == "":
        return np.nan

    return float(value)


def values(rows, field):

    return np.array(
        [number(r.get(field)) for r in rows],
        dtype=float
    )


def mean_valid(items):

    a = np.asarray(items, dtype=float)
    a = a[np.isfinite(a)]

    if len(a) == 0:
        return np.nan

    return float(np.mean(a))


def group_rows(rows, field):

    groups = {}

    for row in rows:
        groups.setdefault(row[field], []).append(row)

    return groups


def sha256(path):

    return hashlib.sha256(
        path.read_bytes()
    ).hexdigest()


def protected_hashes():

    return {
        name: sha256(ROOT / name)
        for name in PROTECTED
    }


def status_legend(statuses):

    return [
        Patch(
            facecolor=STATUS_COLORS[s],
            label=s.replace("_", " ").title()
        )
        for s in statuses
    ]


def save_figure(fig, name, description, sources):

    fig.tight_layout()

    files = []

    for ext in ("png", "svg"):

        path = OUT / f"{name}.{ext}"

        fig.savefig(
            path,
            dpi=DPI,
            bbox_inches="tight",
            facecolor="white"
        )

        assert path.is_file()
        assert path.stat().st_size > 0

        files.append({
            "path": str(path.relative_to(ROOT)),
            "bytes": path.stat().st_size,
            "sha256": sha256(path),
        })

    plt.close(fig)

    manifest.append({
        "figure": name,
        "description": description,
        "sources": sources,
        "files": files,
    })

    print(f"PASS: {name} | PNG + SVG")


def geometric_lines(ax):

    for d in GEOMETRIC_THRESHOLDS:

        ax.axvline(
            d,
            color=GREY,
            linestyle="--",
            linewidth=0.9,
            alpha=0.65
        )


def positive_log(ax, data):

    a = np.asarray(data, dtype=float)
    a = a[np.isfinite(a)]

    if len(a) and np.all(a > 0):
        ax.set_yscale("log")


# ============================================================
# 3. Dataset loading and validation
# ============================================================

def load_datasets():

    print("\n===== DATASET LOADING =====")

    data = {
        "stress": read_csv(
            "01_stress_results.csv", 54
        ),
        "scale_samples": read_csv(
            "02_scalability_samples.csv", 70
        ),
        "scale": read_csv(
            "02_scalability_summary.csv", 7
        ),
        "clearance_samples": read_csv(
            "03_clearance_samples.csv", 240
        ),
        "clearance": read_csv(
            "03_clearance_summary.csv", 80
        ),
        "boundaries": read_csv(
            "03_clearance_boundaries.csv", 12
        ),
        "budget_samples": read_csv(
            "04_budget_samples.csv", 270
        ),
        "budget": read_csv(
            "04_budget_summary.csv", 90
        ),
        "thresholds": read_csv(
            "04_budget_thresholds.csv", 10
        ),
        "recovery": read_csv(
            "04_budget_recovery.csv", 10
        ),
    }

    expected_status = {
        "stress": {
            "SOLVED": 27,
            "SEARCH_LIMIT": 27,
        },
        "scale_samples": {
            "SOLVED": 70,
        },
        "clearance_samples": {
            "SOLVED": 201,
            "SEARCH_LIMIT": 39,
        },
        "budget_samples": {
            "SOLVED": 123,
            "SEARCH_LIMIT": 135,
            "TIMEOUT": 12,
        },
    }

    print("\n===== STATUS VALIDATION =====")

    for key, expected in expected_status.items():

        rows = data[key]

        counts = dict(
            Counter(r["status"] for r in rows)
        )

        assert counts == expected, (key, counts)

        for r in rows:

            if r["status"] == "SOLVED":

                assert r["safe"].lower() == "true"
                assert number(r["unsafe_intervals"]) == 0

                assert (
                    number(r["minimum_separation_m"])
                    + 1e-9
                    >= number(r["required_separation_m"])
                )

            elif r["status"] == "TIMEOUT":

                assert not np.isfinite(
                    number(r["planning_ms"])
                )

                assert not np.isfinite(
                    number(r["astar_calls"])
                )

        print(f"PASS: {key} | {counts}")

    return data


# ============================================================
# 4. M7.1 - Stress matrix
# ============================================================

def fig09_stress_matrix(data):

    rows = data["stress"]

    scenarios = sorted(
        set(r["scenario_id"] for r in rows)
    )

    conditions = sorted(set(
        (
            number(r["required_separation_m"]),
            int(r["max_expansions"])
        )
        for r in rows
    ))

    statuses = ["SOLVED", "SEARCH_LIMIT"]

    matrix = np.full(
        (len(scenarios), len(conditions)),
        np.nan
    )

    names = {}

    for r in rows:

        i = scenarios.index(r["scenario_id"])

        j = conditions.index((
            number(r["required_separation_m"]),
            int(r["max_expansions"])
        ))

        assert np.isnan(matrix[i, j])

        matrix[i, j] = statuses.index(r["status"])

        names[r["scenario_id"]] = r["scenario_name"]

    assert np.isfinite(matrix).all()

    fig, ax = plt.subplots(figsize=(12, 5.2))

    cmap = ListedColormap(
        [STATUS_COLORS[s] for s in statuses]
    )

    ax.imshow(
        matrix,
        cmap=cmap,
        vmin=-0.5,
        vmax=1.5,
        aspect="auto"
    )

    ax.set_xticks(range(len(conditions)))

    ax.set_xticklabels([
        f"{d:.3f} m\nB={b:,}"
        for d, b in conditions
    ], fontsize=8)

    ax.set_yticks(range(len(scenarios)))

    ax.set_yticklabels([
        f"{s} | {names[s]}"
        for s in scenarios
    ])

    for i in range(matrix.shape[0]):
        for j in range(matrix.shape[1]):

            ax.text(
                j, i,
                "S" if matrix[i, j] == 0 else "L",
                ha="center",
                va="center",
                color="white",
                fontweight="bold"
            )

    ax.grid(False)

    ax.set_title(
        "Stress Test Outcome Matrix"
    )

    ax.set_xlabel(
        "Required separation and expansion budget"
    )

    ax.legend(
        handles=status_legend(statuses),
        loc="upper center",
        bbox_to_anchor=(0.5, -0.17),
        ncol=2,
        frameon=False
    )

    save_figure(
        fig,
        "Fig09_Stress_Outcome_Matrix",
        "Stress test outcomes by scenario and condition",
        ["01_stress_results.csv"]
    )


def fig10_stress_runtime(data):

    groups = group_rows(
        data["stress"], "scenario_id"
    )

    fig, ax = plt.subplots(figsize=(9, 5))

    used = set()

    for i, (scenario, rows) in enumerate(
        sorted(groups.items())
    ):

        for status, offset in [
            ("SOLVED", -0.15),
            ("SEARCH_LIMIT", 0.15)
        ]:

            selected = [
                r for r in rows
                if r["status"] == status
            ]

            y = values(selected, "planning_ms")
            y = y[np.isfinite(y) & (y > 0)]

            if len(y) == 0:
                continue

            jitter = np.linspace(
                -0.07, 0.07, len(y)
            )

            ax.scatter(
                i + offset + jitter,
                y,
                s=34,
                alpha=0.8,
                color=STATUS_COLORS[status],
                label=(
                    status.replace("_", " ").title()
                    if status not in used
                    else None
                )
            )

            used.add(status)

    ax.set_xticks(range(len(groups)))
    ax.set_xticklabels(sorted(groups))
    ax.set_yscale("log")
    ax.set_xlabel("Stress scenario")
    ax.set_ylabel("Planning time (ms)")
    ax.set_title("Stress Test Runtime")
    ax.legend(frameon=False)

    save_figure(
        fig,
        "Fig10_Stress_Runtime",
        "Individual stress test runtimes by outcome",
        ["01_stress_results.csv"]
    )


# ============================================================
# 5. M7.2 - Scalability
# ============================================================

def fig11_scalability_runtime(data):

    rows = sorted(
        data["scale"],
        key=lambda r: int(r["robots"])
    )

    x = values(rows, "robots")
    mean = values(rows, "solved_runtime_mean")
    std = values(rows, "solved_runtime_std")
    p95 = values(rows, "solved_runtime_p95")

    fig, ax = plt.subplots(figsize=(8, 5))

    ax.errorbar(
        x, mean,
        yerr=std,
        marker="o",
        capsize=4,
        linewidth=2,
        color=BLUE,
        label="Mean +/- SD"
    )

    ax.plot(
        x, p95,
        marker="s",
        linestyle="--",
        color=ORANGE,
        label="95th percentile"
    )

    positive_log(ax, mean)

    ax.set_xticks(x)
    ax.set_xlabel("Number of robots")
    ax.set_ylabel("Planning time (ms)")
    ax.set_title("Scalability of CBS Planning Time")
    ax.legend(frameon=False)

    save_figure(
        fig,
        "Fig11_Scalability_Runtime",
        "Planning time across robot counts",
        ["02_scalability_summary.csv"]
    )


def fig12_scalability_complexity(data):

    rows = sorted(
        data["scale"],
        key=lambda r: int(r["robots"])
    )

    x = values(rows, "robots")

    fig, axes = plt.subplots(
        1, 2, figsize=(11, 4.6)
    )

    ax = axes[0]

    for field, label, color, marker in [
        (
            "mean_astar_calls_solved",
            "A* calls", BLUE, "o"
        ),
        (
            "mean_replan_calls_solved",
            "Replanning calls", ORANGE, "s"
        ),
    ]:

        y = values(rows, field)

        ax.plot(
            x, y,
            marker=marker,
            linewidth=2,
            color=color,
            label=label
        )

    ax.set_yscale("log")
    ax.set_ylabel("Mean search calls")
    ax.set_title("(a) Search workload")
    ax.legend(frameon=False)

    ax = axes[1]

    ax.plot(
        x,
        values(rows, "mean_astar_time_ratio_pct"),
        color=GREEN,
        marker="o",
        linewidth=2
    )

    ax.set_ylim(0, 105)
    ax.yaxis.set_major_formatter(
        PercentFormatter(100)
    )

    ax.set_ylabel("A* share of planning time")
    ax.set_title("(b) Low-level computation")

    for ax in axes:
        ax.set_xticks(x)
        ax.set_xlabel("Number of robots")

    save_figure(
        fig,
        "Fig12_Scalability_Search_Complexity",
        "Low-level search calls and time contribution",
        ["02_scalability_summary.csv"]
    )


def fig13_scalability_quality(data):

    rows = sorted(
        data["scale"],
        key=lambda r: int(r["robots"])
    )

    x = values(rows, "robots")

    fig, axes = plt.subplots(
        1, 3, figsize=(14, 4.5)
    )

    ax = axes[0]

    ax.plot(
        x,
        values(rows, "soc_lower_bound"),
        "--s",
        color=GREY,
        label="Independent lower bound"
    )

    ax.plot(
        x,
        values(rows, "mean_soc"),
        "-o",
        color=BLUE,
        linewidth=2,
        label="CBS"
    )

    ax.set_ylabel("Sum of costs (steps)")
    ax.set_title("(a) Solution cost")
    ax.legend(frameon=False)

    ax = axes[1]

    ax.plot(
        x,
        values(rows, "mean_soc_overhead_pct"),
        "-o",
        color=ORANGE,
        linewidth=2
    )

    ax.yaxis.set_major_formatter(
        PercentFormatter(100)
    )

    ax.set_ylabel("SOC overhead")
    ax.set_title("(b) Coordination overhead")

    ax = axes[2]

    ax.plot(
        x,
        values(rows, "mean_minimum_separation_m"),
        "-o",
        color=GREEN,
        linewidth=2,
        label="Achieved separation"
    )

    required = number(
        data["scale_samples"][0][
            "required_separation_m"
        ]
    )

    ax.axhline(
        required,
        color=RED,
        linestyle="--",
        label="Required separation"
    )

    ax.set_ylabel("Minimum separation (m)")
    ax.set_title("(c) Safety")
    ax.legend(frameon=False)

    for ax in axes:
        ax.set_xticks(x)
        ax.set_xlabel("Number of robots")

    save_figure(
        fig,
        "Fig13_Scalability_Solution_Quality",
        "SOC, coordination overhead and separation",
        ["02_scalability_summary.csv",
         "02_scalability_samples.csv"]
    )


# ============================================================
# 6. M7.3 - Clearance sensitivity
# ============================================================

def clearance_groups(data):

    groups = group_rows(
        data["clearance"], "scenario"
    )

    return {
        s: sorted(
            rows,
            key=lambda r: number(
                r["required_separation_m"]
            )
        )
        for s, rows in sorted(groups.items())
    }


def fig14_clearance_solved_rate(data):

    groups = clearance_groups(data)

    fig, ax = plt.subplots(figsize=(9, 5))

    for scenario, rows in groups.items():

        ax.plot(
            values(rows, "required_separation_m"),
            values(rows, "solved_rate_pct"),
            marker="o",
            markersize=4,
            linewidth=1.7,
            color=SCENARIO_COLORS[scenario],
            label=f"{scenario}: {SCENARIO_NAMES[scenario]}"
        )

    geometric_lines(ax)

    ax.set_ylim(-5, 105)

    ax.yaxis.set_major_formatter(
        PercentFormatter(100)
    )

    ax.set_xlabel("Required separation (m)")
    ax.set_ylabel("Solved rate")
    ax.set_title("Clearance Sensitivity of Solved Rate")
    ax.legend(frameon=False)

    save_figure(
        fig,
        "Fig14_Clearance_Solved_Rate",
        "Solved rate under the tested expansion budget",
        ["03_clearance_summary.csv"]
    )


def fig15_clearance_cost(data):

    groups = clearance_groups(data)

    fig, axes = plt.subplots(
        1, 2, figsize=(12, 4.8)
    )

    for scenario, rows in groups.items():

        x = values(rows, "required_separation_m")

        for ax, field in zip(
            axes,
            ["mean_soc", "mean_soc_overhead_pct"]
        ):

            ax.plot(
                x,
                values(rows, field),
                marker="o",
                markersize=3.5,
                color=SCENARIO_COLORS[scenario],
                label=scenario
            )

    axes[0].set_ylabel("Sum of costs (steps)")
    axes[0].set_title("(a) Solution cost")

    axes[1].set_ylabel("SOC overhead")
    axes[1].yaxis.set_major_formatter(
        PercentFormatter(100)
    )

    axes[1].set_title("(b) Coordination overhead")

    for ax in axes:
        geometric_lines(ax)
        ax.set_xlabel("Required separation (m)")
        ax.legend(frameon=False)

    save_figure(
        fig,
        "Fig15_Clearance_Solution_Cost",
        "Solution cost for successfully solved cases only",
        ["03_clearance_summary.csv"]
    )


def fig16_clearance_computation(data):

    groups = clearance_groups(data)

    fig, axes = plt.subplots(
        2, 2, figsize=(12, 8)
    )

    specs = [
        (
            axes[0, 0],
            "solved_runtime_mean",
            "(a) Solved planning time",
            "Mean planning time (ms)"
        ),
        (
            axes[0, 1],
            "limited_runtime_mean",
            "(b) Search-limited planning time",
            "Mean planning time (ms)"
        ),
        (
            axes[1, 0],
            "mean_astar_calls_solved",
            "(c) A* calls: solved",
            "Mean A* calls"
        ),
        (
            axes[1, 1],
            "mean_astar_calls_limited",
            "(d) A* calls: search-limited",
            "Mean A* calls"
        ),
    ]

    for ax, field, title, ylabel in specs:

        for scenario, rows in groups.items():

            ax.plot(
                values(rows, "required_separation_m"),
                values(rows, field),
                "-o",
                markersize=3,
                color=SCENARIO_COLORS[scenario],
                label=scenario
            )

        geometric_lines(ax)

        ax.set_yscale("log")
        ax.set_xlabel("Required separation (m)")
        ax.set_ylabel(ylabel)
        ax.set_title(title)
        ax.legend(frameon=False)

    save_figure(
        fig,
        "Fig16_Clearance_Computational_Cost",
        "Solved and search-limited computational costs",
        ["03_clearance_summary.csv"]
    )


def fig17_boundary_sensitivity(data):

    rows = sorted(
        data["boundaries"],
        key=lambda r: (
            r["scenario"],
            r["threshold_id"]
        )
    )

    labels = [
        f"{r['scenario']}\n{r['threshold_id']}"
        for r in rows
    ]

    x = np.arange(len(rows))
    width = 0.35

    runtime = values(
        rows, "runtime_ratio_above_below"
    )

    calls = values(
        rows, "astar_ratio_above_below"
    )

    fig, axes = plt.subplots(
        2, 1,
        figsize=(12, 8),
        sharex=True
    )

    ax = axes[0]

    ax.bar(
        x - width / 2,
        runtime,
        width,
        color=BLUE,
        label="Runtime ratio"
    )

    ax.bar(
        x + width / 2,
        calls,
        width,
        color=ORANGE,
        label="A* call ratio"
    )

    ax.set_yscale("log")
    ax.axhline(1, color=GREY, linestyle="--")

    for i in range(len(rows)):

        if not np.isfinite(runtime[i]):

            ax.text(
                i, 1.1,
                "N/A",
                rotation=90,
                ha="center",
                va="bottom",
                fontsize=8
            )

    ax.set_ylabel("Above / below ratio")
    ax.set_title("(a) Computational sensitivity")
    ax.legend(frameon=False)

    ax = axes[1]

    for offset, field, label, color in [
        (
            -0.25,
            "below_solved_rate_pct",
            "Below threshold",
            BLUE
        ),
        (
            0,
            "exact_solved_rate_pct",
            "At threshold",
            GREEN
        ),
        (
            0.25,
            "above_solved_rate_pct",
            "Above threshold",
            ORANGE
        ),
    ]:

        ax.bar(
            x + offset,
            values(rows, field),
            width=0.24,
            color=color,
            label=label
        )

    ax.set_ylim(0, 110)

    ax.yaxis.set_major_formatter(
        PercentFormatter(100)
    )

    ax.set_ylabel("Solved rate")
    ax.set_title("(b) Boundary solved rate")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)

    ax.set_xlabel(
        "Scenario and geometric threshold"
    )

    ax.legend(frameon=False, ncol=3)

    fig.suptitle(
        "Geometric Boundary Sensitivity\n"
        "G01 = 0.353553 m; "
        "G02 = 0.500000 m; "
        "G03 = 0.707107 m",
        fontsize=13
    )

    save_figure(
        fig,
        "Fig17_Geometric_Boundary_Sensitivity",
        "Computational and solved-rate changes near thresholds",
        ["03_clearance_boundaries.csv"]
    )


# ============================================================
# 7. M7.4 - Search budget
# ============================================================

def fig18_budget_matrix(data):

    rows = data["budget_samples"]

    cases = sorted(set(
        r["case_id"] for r in rows
    ))

    budgets = sorted(set(
        int(r["budget"]) for r in rows
    ))

    statuses = [
        "SOLVED",
        "SEARCH_LIMIT",
        "TIMEOUT"
    ]

    matrix = np.full(
        (len(cases), len(budgets)),
        np.nan
    )

    annotations = {}

    for i, case in enumerate(cases):

        for j, budget in enumerate(budgets):

            selected = [
                r for r in rows
                if r["case_id"] == case
                and int(r["budget"]) == budget
            ]

            assert len(selected) == 3

            counts = Counter(
                r["status"] for r in selected
            )

            assert len(counts) == 1, counts

            status = next(iter(counts))

            matrix[i, j] = statuses.index(status)

            annotations[i, j] = {
                "SOLVED": "S",
                "SEARCH_LIMIT": "L",
                "TIMEOUT": "T",
            }[status]

    fig, ax = plt.subplots(figsize=(11, 6.4))

    cmap = ListedColormap([
        STATUS_COLORS[s] for s in statuses
    ])

    norm = BoundaryNorm(
        [-0.5, 0.5, 1.5, 2.5],
        cmap.N
    )

    ax.imshow(
        matrix,
        cmap=cmap,
        norm=norm,
        aspect="auto"
    )

    for (i, j), label in annotations.items():

        ax.text(
            j, i, label,
            ha="center",
            va="center",
            color="white",
            fontweight="bold"
        )

    ax.set_xticks(range(len(budgets)))
    ax.set_xticklabels([
        f"{b:,}" for b in budgets
    ])

    ax.set_yticks(range(len(cases)))
    ax.set_yticklabels(cases)

    ax.set_xlabel("High-level expansion limit")
    ax.set_ylabel("Benchmark case")
    ax.set_title("Search Budget Outcome Matrix")

    ax.grid(False)

    ax.legend(
        handles=status_legend(statuses),
        loc="upper center",
        bbox_to_anchor=(0.5, -0.12),
        ncol=3,
        frameon=False
    )

    save_figure(
        fig,
        "Fig18_Search_Budget_Outcome_Matrix",
        "Outcome matrix with consistent repeated runs",
        ["04_budget_samples.csv"]
    )


def fig19_budget_solved_rate(data):

    groups = group_rows(
        data["budget_samples"], "budget"
    )

    budgets = sorted(
        int(k) for k in groups
    )

    statuses = [
        "SOLVED",
        "SEARCH_LIMIT",
        "TIMEOUT"
    ]

    fig, ax = plt.subplots(figsize=(9, 5))

    x = np.arange(len(budgets))
    bottom = np.zeros(len(budgets))

    for status in statuses:

        rates = []

        for budget in budgets:

            rows = groups[str(budget)]

            count = sum(
                r["status"] == status
                for r in rows
            )

            rates.append(
                100 * count / len(rows)
            )

        rates = np.asarray(rates)

        ax.bar(
            x,
            rates,
            bottom=bottom,
            color=STATUS_COLORS[status],
            label=status.replace("_", " ").title()
        )

        if status == "SOLVED":

            for i, rate in enumerate(rates):

                ax.text(
                    i,
                    rate / 2,
                    f"{rate:.0f}%",
                    color="white",
                    ha="center",
                    va="center",
                    fontweight="bold"
                )

        bottom += rates

    ax.set_xticks(x)

    ax.set_xticklabels(
        [f"{b:,}" for b in budgets],
        rotation=30
    )

    ax.set_ylim(0, 100)

    ax.yaxis.set_major_formatter(
        PercentFormatter(100)
    )

    ax.set_xlabel("High-level expansion limit")
    ax.set_ylabel("Percentage of runs")
    ax.set_title("Search Budget Outcome Distribution")

    ax.legend(
        frameon=False,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.22),
        ncol=3
    )

    save_figure(
        fig,
        "Fig19_Search_Budget_Solved_Rate",
        "Outcome proportions across nine tested budgets",
        ["04_budget_samples.csv"]
    )


def fig20_first_successful_budget(data):

    rows = sorted(
        data["thresholds"],
        key=lambda r: r["case_id"]
    )

    fig, ax = plt.subplots(figsize=(10, 5.8))

    y = np.arange(len(rows))

    for i, r in enumerate(rows):

        budget = number(
            r["first_fully_solved_budget"]
        )

        limit = number(
            r["largest_tested_budget"]
        )

        if np.isfinite(budget):

            ax.scatter(
                budget, i,
                s=70,
                color=GREEN,
                zorder=3
            )

            ax.text(
                budget * 1.15,
                i,
                f"{budget:,.0f}",
                va="center",
                fontsize=9
            )

        else:

            ax.scatter(
                limit, i,
                marker=">",
                s=80,
                color=RED,
                zorder=3
            )

            ax.text(
                limit / 1.2,
                i,
                "Not solved",
                ha="right",
                va="center",
                color=RED,
                fontsize=9
            )

    ax.set_xscale("log")
    ax.set_xlim(30, 90000)

    ax.set_yticks(y)

    ax.set_yticklabels([
        f"{r['case_id']} | {r['scenario']} | "
        f"{number(r['clearance_m']):.3f} m"
        for r in rows
    ])

    ax.invert_yaxis()

    ax.set_xlabel("Tested expansion budget")
    ax.set_title("First Fully Successful Tested Budget")

    ax.legend(
        handles=[
            Patch(
                facecolor=GREEN,
                label="All repeats solved"
            ),
            Patch(
                facecolor=RED,
                label="Not solved within tested limits"
            ),
        ],
        frameon=False,
        loc="lower left"
    )

    save_figure(
        fig,
        "Fig20_First_Successful_Budget",
        "First tested budget solving all repeated runs",
        ["04_budget_thresholds.csv"]
    )


def fig21_budget_runtime(data):

    rows = data["budget_samples"]

    config = json.loads(
        (DATA / "04_budget_summary.json").read_text(
            encoding="utf-8"
        )
    )

    timeout_s = float(
        config["configuration"]["hard_timeout_s"]
    )

    budgets = sorted(set(
        int(r["budget"]) for r in rows
    ))

    fig, ax = plt.subplots(figsize=(10, 5.6))

    markers = {
        "SOLVED": "o",
        "SEARCH_LIMIT": "s",
        "TIMEOUT": "^",
    }

    for status in markers:

        selected = [
            r for r in rows
            if r["status"] == status
        ]

        x = values(selected, "budget")
        y = values(selected, "wall_ms") / 1000

        valid = np.isfinite(y) & (y > 0)

        ax.scatter(
            x[valid],
            y[valid],
            marker=markers[status],
            s=32,
            alpha=0.55,
            color=STATUS_COLORS[status],
            label=status.replace("_", " ").title()
        )

    ax.axhline(
        timeout_s,
        color=RED,
        linestyle="--",
        linewidth=1.5,
        label=f"Timeout setting: {timeout_s:g} s"
    )

    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xticks(budgets)

    ax.set_xticklabels(
        [f"{b:,}" for b in budgets],
        rotation=30
    )

    ax.set_xlabel("High-level expansion limit")
    ax.set_ylabel("Observed wall-clock time (s)")
    ax.set_title("Search Budget Runtime and Timeout")
    ax.legend(frameon=False)

    save_figure(
        fig,
        "Fig21_Budget_Runtime_Timeout",
        "Wall-clock time including timed-out runs",
        ["04_budget_samples.csv",
         "04_budget_summary.json"]
    )


def fig22_unresolved_growth(data):

    unresolved = {
        r["case_id"]
        for r in data["thresholds"]
        if not np.isfinite(
            number(r["first_fully_solved_budget"])
        )
    }

    rows = [
        r for r in data["budget_samples"]
        if r["case_id"] in unresolved
    ]

    cases = group_rows(rows, "case_id")

    fig, axes = plt.subplots(
        1, 2, figsize=(12, 5)
    )

    colors = [BLUE, ORANGE, GREEN, PURPLE]

    for index, (case, samples) in enumerate(
        sorted(cases.items())
    ):

        color = colors[index % len(colors)]

        grouped = group_rows(samples, "budget")

        budgets = sorted(
            int(b) for b in grouped
        )

        calls = []
        times = []
        timeout_budgets = []
        timeout_times = []

        for budget in budgets:

            selected = grouped[str(budget)]

            limited = [
                r for r in selected
                if r["status"] == "SEARCH_LIMIT"
            ]

            timed_out = [
                r for r in selected
                if r["status"] == "TIMEOUT"
            ]

            calls.append(
                mean_valid(
                    values(limited, "astar_calls")
                )
            )

            times.append(
                mean_valid(
                    values(limited, "wall_ms")
                ) / 1000
            )

            if timed_out:

                timeout_budgets.append(budget)

                timeout_times.append(
                    mean_valid(
                        values(timed_out, "wall_ms")
                    ) / 1000
                )

        axes[0].plot(
            budgets,
            calls,
            "-o",
            color=color,
            label=case,
            markersize=4
        )

        axes[1].plot(
            budgets,
            times,
            "-o",
            color=color,
            label=case,
            markersize=4
        )

        axes[1].scatter(
            timeout_budgets,
            timeout_times,
            marker="^",
            s=70,
            color=color,
            edgecolor="black",
            linewidth=0.5
        )

    axes[0].set_ylabel("Mean A* calls")
    axes[0].set_title("(a) Search workload")

    axes[1].set_ylabel("Mean wall-clock time (s)")
    axes[1].set_title("(b) Runtime and timeout")

    for ax in axes:

        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xlabel("High-level expansion limit")
        ax.legend(frameon=False)

    axes[1].text(
        0.97, 0.03,
        "Triangles: timed-out runs",
        transform=axes[1].transAxes,
        ha="right",
        va="bottom",
        fontsize=9
    )

    fig.suptitle(
        "Search Growth in Unresolved Cases",
        fontsize=13
    )

    save_figure(
        fig,
        "Fig22_Unresolved_Case_Search_Growth",
        "Search growth without imputing missing timeout metrics",
        ["04_budget_samples.csv",
         "04_budget_thresholds.csv"]
    )


# ============================================================
# 8. Final audit
# ============================================================

def final_audit(before):

    print("\n===== FIGURE INTEGRITY CHECK =====")

    assert len(manifest) == 14

    expected_ids = {
        f"Fig{i:02d}" for i in range(9, 23)
    }

    actual_ids = {
        item["figure"].split("_")[0]
        for item in manifest
    }

    assert actual_ids == expected_ids

    total_files = 0

    for item in manifest:

        assert len(item["files"]) == 2

        for entry in item["files"]:

            path = ROOT / entry["path"]

            assert path.is_file()
            assert path.stat().st_size > 0

            assert sha256(path) == entry["sha256"]

            if path.suffix == ".png":

                with path.open("rb") as f:
                    assert f.read(8) == b"\x89PNG\r\n\x1a\n"

            elif path.suffix == ".svg":

                assert "<svg" in path.read_text(
                    encoding="utf-8"
                )

            total_files += 1

        print(f"PASS: {item['figure']}")

    assert total_files == 28

    print("\n===== PROTECTED FILE CHECK =====")

    after = protected_hashes()

    assert before == after

    stress = importlib.import_module(
        "01_stress_matrix"
    )

    stress.verify_protected_files()

    print("PASS: Protected files unchanged")

    summary = {
        "version": "1.0",
        "figures": len(manifest),
        "files": total_files,
        "png_dpi": DPI,
        "protected_files_unchanged": True,
        "manifest": manifest,
        "status": "PASS",
    }

    path = DATA / "05_figure_manifest.json"

    path.write_text(
        json.dumps(summary, indent=2),
        encoding="utf-8"
    )

    print("\n===== FINAL SUMMARY =====")
    print("Figures:", len(manifest))
    print("PNG files:", total_files // 2)
    print("SVG files:", total_files // 2)
    print("Total files:", total_files)
    print("Output:", OUT)
    print("Manifest:", path)

    print("\nM7 SCIENTIFIC VISUALIZATION: PASS")


# ============================================================
# 9. Main
# ============================================================

def main():

    print("=" * 70)
    print("M7.5 SCIENTIFIC VISUALIZATION V1.0")
    print("=" * 70)

    print("Root:", ROOT)
    print("NumPy:", np.__version__)
    print("Matplotlib:", matplotlib.__version__)

    print("\n===== INITIAL INTEGRITY CHECK =====")

    stress = importlib.import_module(
        "01_stress_matrix"
    )

    stress.verify_protected_files()

    before = protected_hashes()

    data = load_datasets()

    print("\n===== M7.1 STRESS FIGURES =====")

    fig09_stress_matrix(data)
    fig10_stress_runtime(data)

    print("\n===== M7.2 SCALABILITY FIGURES =====")

    fig11_scalability_runtime(data)
    fig12_scalability_complexity(data)
    fig13_scalability_quality(data)

    print("\n===== M7.3 CLEARANCE FIGURES =====")

    fig14_clearance_solved_rate(data)
    fig15_clearance_cost(data)
    fig16_clearance_computation(data)
    fig17_boundary_sensitivity(data)

    print("\n===== M7.4 SEARCH BUDGET FIGURES =====")

    fig18_budget_matrix(data)
    fig19_budget_solved_rate(data)
    fig20_first_successful_budget(data)
    fig21_budget_runtime(data)
    fig22_unresolved_growth(data)

    final_audit(before)


if __name__ == "__main__":
    main()
