#!/usr/bin/env python3
"""Зведення результатів експериментів: таблиці (CSV, Markdown) і графіки (PNG).

Використання:
    python3 scripts/analyze_results.py [каталог_результатів] [каталог_виводу]
За замовчуванням: experiments/results -> experiments/analysis
"""
import csv
import glob
import json
import os
import statistics
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROUTE_OFFSETS = [(5.8, 1.4), (8.2, 0.5), (7.0, -0.4), (5.2, -1.1), (4.0, -0.1)]
PILLARS = [(-2.0, 3.0), (-6.5, 3.0), (-6.0, -3.2)]
OBSTACLE = (-4.0, -1.0, 0.6)       # x, y, сторона - перешкода сценарію Т4

COLUMNS = [
    ("parameter_value", "Відступ, м"),
    ("planned_length_m", "Довжина шляху, м"),
    ("replanned_length_m", "Довжина перебудов, м"),
    ("distance_flown_m", "Пройдено, м"),
    ("planning_time_total_ms", "Час планування, мс"),
    ("expanded_cells", "Розгорн. клітини"),
    ("replans", "Перебудов"),
    ("mission_duration_s", "Тривалість, с"),
    ("min_obstacle_distance_m", "Мін. відстань, м"),
    ("waypoint_error_max_m", "Макс. похибка, м"),
    ("success", "Успіх"),
]


def load_runs(results_dir):
    runs = []
    for path in sorted(glob.glob(os.path.join(results_dir, "*", "summary.json"))):
        with open(path, encoding="utf-8") as handle:
            summary = json.load(handle)
        summary["run_dir"] = os.path.dirname(path)
        summary["run_id"] = os.path.basename(os.path.dirname(path))
        runs.append(summary)
    return runs


def fmt(value):
    if isinstance(value, bool):
        return "так" if value else "ні"
    if isinstance(value, float):
        return f"{value:.2f}".rstrip("0").rstrip(".") if abs(value) >= 1 else f"{value:.3f}"
    return "" if value is None else str(value)


def write_tables(runs, out_dir):
    with open(os.path.join(out_dir, "runs.csv"), "w", newline="", encoding="utf-8") as h:
        writer = csv.writer(h)
        writer.writerow(["run_id", "scenario"] + [c for c, _ in COLUMNS])
        for run in runs:
            writer.writerow([run["run_id"], run["scenario"]] + [run.get(c) for c, _ in COLUMNS])
    lines = ["| Запуск | Сценарій | " + " | ".join(t for _, t in COLUMNS) + " |",
             "|" + "---|" * (len(COLUMNS) + 2)]
    for run in runs:
        lines.append(f"| {run['run_id']} | {run['scenario']} | "
                     + " | ".join(fmt(run.get(c)) for c, _ in COLUMNS) + " |")
    with open(os.path.join(out_dir, "runs.md"), "w", encoding="utf-8") as h:
        h.write("\n".join(lines) + "\n")


def group_by_margin(runs):
    groups = {}
    for run in runs:
        if run["scenario"] == "t4_dynamic":
            groups.setdefault(run["parameter_value"], []).append(run)
    return dict(sorted(groups.items()))


def mean(values):
    values = [v for v in values if v is not None]
    return statistics.mean(values) if values else None


def write_summary_table(groups, out_dir):
    keys = [c for c, _ in COLUMNS if c not in ("parameter_value", "success")]
    header = ["Відступ, м", "Запусків"] + [t for c, t in COLUMNS if c in keys] + ["Успішних"]
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    with open(os.path.join(out_dir, "summary_by_margin.csv"), "w", newline="",
              encoding="utf-8") as h:
        writer = csv.writer(h)
        writer.writerow(["margin", "runs"] + keys + ["successes"])
        for margin, items in groups.items():
            means = [mean([r.get(k) for r in items]) for k in keys]
            ok = sum(1 for r in items if r["success"])
            writer.writerow([margin, len(items)] + [None if m is None else round(m, 3)
                                                    for m in means] + [ok])
            lines.append("| " + " | ".join(
                [fmt(margin), str(len(items))] + [fmt(round(m, 3)) if m is not None else ""
                                                  for m in means] + [f"{ok}/{len(items)}"]) + " |")
    with open(os.path.join(out_dir, "summary_by_margin.md"), "w", encoding="utf-8") as h:
        h.write("\n".join(lines) + "\n")


def plot_metrics(groups, out_dir):
    margins = list(groups)
    panels = [
        ("Довжина шляху, м", ["planned_length_m", "replanned_length_m", "distance_flown_m"],
         ["запланована", "сума перебудов", "пройдена"]),
        ("Мінімальна відстань до перешкод, м", ["min_obstacle_distance_m"], None),
        ("Тривалість місії, с", ["mission_duration_s"], None),
        ("Розгорнуті клітини, шт.", ["expanded_cells"], None),
        ("Кількість перебудов, шт.", ["replans"], None),
        ("Максимальна похибка точок, м", ["waypoint_error_max_m"], None),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(14, 7))
    for ax, (title, keys, labels) in zip(axes.ravel(), panels):
        for i, key in enumerate(keys):
            ys = [mean([r.get(key) for r in groups[m]]) for m in margins]
            ax.plot(margins, ys, marker="o", label=(labels[i] if labels else None))
            for m in margins:
                pts = [r.get(key) for r in groups[m] if r.get(key) is not None]
                ax.scatter([m] * len(pts), pts, s=12, color="gray", zorder=1)
        ax.set_title(title, fontsize=10)
        ax.set_xlabel("Безпечний відступ, м")
        ax.set_xticks(margins)
        ax.grid(alpha=0.3)
        if labels:
            ax.legend(fontsize=8)
    fig.suptitle("Вплив безпечного відступу (сценарій Т4, середнє за запусками)")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "margin_metrics.png"), dpi=150)
    plt.close(fig)


def draw_arena(ax):
    ax.add_patch(Rectangle((-9.9, -5.0), 12.9, 10.0, fill=False, lw=2, color="black"))
    for x, y in PILLARS:
        ax.add_patch(Rectangle((x - 0.4, y - 0.4), 0.8, 0.8, color="tab:brown"))
    ax.set_aspect("equal")
    ax.set_xlim(-10.5, 3.6)
    ax.set_ylim(-5.5, 5.5)
    ax.grid(alpha=0.2)
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")


def read_telemetry(run_dir):
    xs, ys = [], []
    with open(os.path.join(run_dir, "telemetry.csv"), encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            if row["state"] in ("NAVIGATE", "SETTLE"):
                xs.append(float(row["x"]))
                ys.append(float(row["y"]))
    return xs, ys


def plot_trajectories(groups, out_dir):
    fig, ax = plt.subplots(figsize=(10, 5.5))
    draw_arena(ax)
    ox, oy, side = OBSTACLE
    ax.add_patch(Rectangle((ox - side / 2, oy - side / 2), side, side, color="tab:red",
                           label="динамічна перешкода"))
    for (dx, dy), i in zip(ROUTE_OFFSETS, range(5)):
        ax.plot(-dx, -dy, "k*", ms=11)
        ax.annotate(f"P{i + 1}", (-dx, -dy), textcoords="offset points", xytext=(4, 6))
    ax.plot(0, 0, "g^", ms=9, label="старт")
    colors = plt.cm.viridis(np.linspace(0, 0.9, max(len(groups), 1)))
    for color, (margin, items) in zip(colors, groups.items()):
        xs, ys = read_telemetry(items[0]["run_dir"])
        ax.plot(xs, ys, color=color, lw=1.5, label=f"відступ {margin} м")
    ax.legend(fontsize=8, loc="lower left")
    ax.set_title("Траєкторії польоту за різних безпечних відступів (Т4)")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "trajectories.png"), dpi=150)
    plt.close(fig)


def plot_map_with_paths(run, out_dir, name):
    """Карта SLAM, спланований шлях (перший і після перебудов) та траєкторія."""
    map_file = os.path.join(run["run_dir"], "map.npz")
    paths_file = os.path.join(run["run_dir"], "paths.json")
    if not (os.path.exists(map_file) and os.path.exists(paths_file)):
        return
    grid = np.load(map_file)
    data, res, origin = grid["data"], float(grid["resolution"]), grid["origin"]
    extent = [origin[0], origin[0] + data.shape[1] * res,
              origin[1], origin[1] + data.shape[0] * res]
    image = np.where(data == -1, 0.6, np.where(data >= 50, 0.0, 1.0))
    fig, ax = plt.subplots(figsize=(10, 5.5))
    ax.imshow(image, cmap="gray", origin="lower", extent=extent, vmin=0, vmax=1)
    with open(paths_file, encoding="utf-8") as handle:
        paths = json.load(handle)
    for item in paths:
        pts = np.array(item["path"])
        style = ("--", 1.0) if item["kind"] == "replan" else ("-", 1.6)
        ax.plot(pts[:, 0], pts[:, 1], style[0], lw=style[1],
                label=f"{item['kind']} до P{item['goal_index'] + 1}")
    xs, ys = read_telemetry(run["run_dir"])
    ax.plot(xs, ys, "r:", lw=1.8, label="траєкторія (одометрія)")
    for i, (dx, dy) in enumerate(ROUTE_OFFSETS):
        ax.plot(-dx, -dy, "b*", ms=10)
        ax.annotate(f"P{i + 1}", (-dx, -dy), textcoords="offset points", xytext=(4, 6))
    ax.legend(fontsize=7, loc="upper left", ncol=2)
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_title(f"Карта SLAM і шляхи ({name})")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, f"map_paths_{name}.png"), dpi=150)
    plt.close(fig)


def main():
    results = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "experiments", "results")
    out_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "experiments", "analysis")
    os.makedirs(out_dir, exist_ok=True)
    runs = load_runs(results)
    if not runs:
        sys.exit(f"Немає результатів у {results}")
    write_tables(runs, out_dir)
    groups = group_by_margin(runs)
    if groups:
        write_summary_table(groups, out_dir)
        plot_metrics(groups, out_dir)
        plot_trajectories(groups, out_dir)
    for run in runs:
        plot_map_with_paths(run, out_dir, run["run_id"])
    print(f"Оброблено запусків: {len(runs)}; результати: {out_dir}")


if __name__ == "__main__":
    main()
