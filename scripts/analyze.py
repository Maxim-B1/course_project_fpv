#!/usr/bin/env python3
"""Зведена таблиця та графіки за results/: python3 scripts/analyze.py"""
import csv
import json
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

RESULTS = Path(__file__).resolve().parents[1] / "results"
FIGURES = RESULTS / "figures"
METRICS = {
    "planned_length_m": "Довжина маршруту, м",
    "actual_distance_m": "Пройдена відстань, м",
    "planning_time_ms": "Час планування, мс",
    "expanded_cells": "Розгорнуті клітини, шт.",
    "replans": "Перебудови, шт.",
    "ortho_steps": "Прямі переходи, шт.",
    "diag_steps": "Діагональні переходи, шт.",
    "turns": "Повороти, шт.",
    "mission_time_s": "Час місії, с",
    "min_obstacle_distance_m": "Мін. відстань, м",
    "mean_waypoint_error_m": "Похибка точки, м",
}
BLUE, ORANGE, GRAY = "#2a6fb0", "#d9772b", "#555555"


def load_rows():
    with (RESULTS / "experiments.csv").open(encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def summarize(rows):
    """Середнє та стандартне відхилення показників T5 для кожного відступу."""
    groups = defaultdict(list)
    for row in rows:
        if row["scenario"] == "T5":
            groups[float(row["safe_distance_m"])].append(row)
    summary = {}
    for margin, items in sorted(groups.items()):
        done = [r for r in items if r["success"] == "так"]
        stats = {}
        for key in METRICS:
            values = [float(r[key]) for r in done]
            stats[key] = (np.mean(values), np.std(values, ddof=1) if len(values) > 1 else 0.0) if values else None
        summary[margin] = {"runs": len(items), "success": len(done), "stats": stats}
    return summary


def write_summary(summary):
    with (RESULTS / "summary_T5.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["Показник"] + [f"{m:.1f} м" for m in summary])
        writer.writerow(["Успішні запуски"] + [f"{s['success']}/{s['runs']}" for s in summary.values()])
        for key, title in METRICS.items():
            cells = []
            for item in summary.values():
                value = item["stats"][key]
                cells.append("-" if value is None else f"{value[0]:.3f} ± {value[1]:.3f}")
            writer.writerow([title] + cells)


def plot_summary(summary):
    keys = ["planned_length_m", "mission_time_s", "min_obstacle_distance_m", "expanded_cells"]
    figure, axes = plt.subplots(2, 2, figsize=(9, 6.2))
    for axis, key in zip(axes.flat, keys):
        points = [(m, *s["stats"][key]) for m, s in summary.items() if s["stats"][key]]
        x, mean, std = zip(*points)
        axis.errorbar(x, mean, std, marker="o", color=BLUE, capsize=4)
        for px, py in zip(x, mean):
            axis.annotate(f"{py:.2f}" if py < 1000 else f"{py:.0f}", (px, py), xytext=(6, 6),
                          textcoords="offset points", fontsize=9)
        axis.set(title=METRICS[key], xlabel="Безпечний відступ, м", xticks=x)
        axis.margins(0.15, 0.25)
        axis.grid(alpha=0.3)
    save(figure, "t5_summary")


def plot_run(run_dir, name, title):
    """Карта SLAM, заплановані шляхи, фактична траєкторія."""
    data = np.load(run_dir / "map.npz")
    cells, resolution, origin = data["cells"], float(data["resolution"]), data["origin"]
    saved = json.loads((run_dir / "paths.json").read_text(encoding="utf-8"))
    with (run_dir / "telemetry.csv").open(encoding="utf-8") as stream:
        track = [r for r in csv.DictReader(stream) if r["state"] in ("PLAN", "FOLLOW", "HOLD_POINT", "LAND")]
    image = np.full(cells.shape, 0.8)
    image[cells >= 0] = 1.0
    image[cells >= 65] = 0.0
    figure, axis = plt.subplots(figsize=(9, 5.4))
    axis.imshow(image, cmap="gray", origin="lower", vmin=0, vmax=1, extent=[
        origin[0], origin[0] + cells.shape[1] * resolution, origin[1], origin[1] + cells.shape[0] * resolution])
    labelled = False
    for item in saved["paths"]:
        if item["points"]:
            axis.plot(*zip(*item["points"]), "--", color=ORANGE, lw=1.3, label=None if labelled else "заплановані шляхи")
            labelled = True
    axis.plot([float(r["x_m"]) for r in track], [float(r["y_m"]) for r in track], color=BLUE, lw=1.8,
              label="фактична траєкторія")
    for index, (x, y) in enumerate(saved["targets"], 1):
        axis.plot(x, y, "o", color="#b02a2a", ms=5)
        axis.annotate(f"P{index}", (x, y), xytext=(5, 5), textcoords="offset points", color="#b02a2a")
    axis.set(title=title, xlabel="x, м", ylabel="y, м", xlim=(-2, 10.5), ylim=(-1.6, 5))
    axis.legend(loc="upper right")
    save(figure, name)


def plot_telemetry(run_dir, name, title):
    with (run_dir / "telemetry.csv").open(encoding="utf-8") as stream:
        rows = [r for r in csv.DictReader(stream) if r["state"] not in ("WAIT_READY", "PREPARE")]
    time = np.array([float(r["time_s"]) for r in rows])
    time -= time[0]
    figure, axes = plt.subplots(3, 1, figsize=(9, 6.5), sharex=True)
    for axis, key, label in zip(axes, ("altitude_m", "speed_mps", "nearest_m"),
                                ("Висота, м", "Швидкість, м/с", "До перешкоди, м")):
        axis.plot(time, [float(r[key]) for r in rows], color=BLUE)
        axis.set_ylabel(label)
        axis.grid(alpha=0.3)
    axes[1].axhline(0.7, color=GRAY, ls="--", lw=1)
    axes[2].axhline(0.4, color=GRAY, ls="--", lw=1)
    axes[0].set_title(title)
    axes[2].set_xlabel("Час від початку зльоту, с")
    save(figure, name)


def save(figure, name):
    figure.tight_layout()
    figure.savefig(FIGURES / f"{name}.png", dpi=160)
    plt.close(figure)


def main():
    FIGURES.mkdir(parents=True, exist_ok=True)
    rows = load_rows()
    summary = summarize(rows)
    if summary:
        write_summary(summary)
        plot_summary(summary)
    latest = {}
    for row in rows:
        key = row["scenario"] if row["scenario"] != "T5" else f"T5_{float(row['safe_distance_m']):.1f}"
        latest[key] = row["run_id"]
    for key, run_id in latest.items():
        run_dir = RESULTS / "runs" / run_id
        if key != "T1" and (run_dir / "map.npz").exists():
            plot_run(run_dir, f"map_{key}", f"Сценарій {key.replace('_', ', відступ ')}")
            plot_telemetry(run_dir, f"telemetry_{key}", f"Телеметрія, сценарій {key.replace('_', ', відступ ')}")
    print((RESULTS / "summary_T5.csv").read_text(encoding="utf-8") if summary else "Запусків T5 немає")


if __name__ == "__main__":
    main()
