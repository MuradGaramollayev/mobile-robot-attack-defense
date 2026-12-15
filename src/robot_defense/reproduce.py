"""Run all scenarios: python -m robot_defense.reproduce [--quick]"""

import argparse
import json
from dataclasses import replace
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from .config import Config
from .simulation import SCENARIOS, simulate

ROOT = Path(__file__).resolve().parents[2]
RED, BLUE, GREY = "#b91c1c", "#1d4ed8", "#94a3b8"
TITLES = {
    "odometry_bias": "Odometry bias",
    "gyro_bias": "Gyro bias",
    "odometry_and_gyro_bias": "Odometry and gyro bias",
    "command_injection": "Command injection",
    "command_replay": "Command replay",
    "command_blocking": "Command blocking",
}


def metrics(scenario: str, defended: bool, seeds: range, config: Config) -> dict[str, float]:
    """Average results over the seeds."""
    runs = [simulate(scenario, seed, defended=defended, config=config) for seed in seeds]
    return {
        "estimation_error_m": float(np.mean([r.estimation_error(config) for r in runs])),
        "peak_deviation_m": float(np.mean([r.peak_deviation(config) for r in runs])),
        "distance_m": float(np.mean([r.distance(config) for r in runs])),
        "stopped_share": float(np.mean([r.stopped[r.after(config)].mean() for r in runs])),
        "rejected_frames": float(np.mean([r.rejected_frames for r in runs])),
        "rejected_readings": float(np.mean([r.rejected_readings for r in runs])),
    }


def main() -> None:
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quick", action="store_true", help="small run, writes nothing")
    quick = parser.parse_args().quick
    config = Config()
    seeds = range(2 if quick else 30)
    names = {False: "undefended", True: "defended"}
    results = {
        s: {names[d]: metrics(s, d, seeds, config) for d in (False, True)} for s in SCENARIOS
    }
    sizes = [0.0, 0.02, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4]
    sweep = {names[d]: [] for d in (False, True)}
    stopped = []
    for size in sizes:
        variant = replace(config, odometry_speed_bias=size, odometry_turn_bias=0.0)
        rows = {d: metrics("odometry_bias", d, seeds, variant) for d in (False, True)}
        for d, row in rows.items():
            sweep[names[d]].append(row["peak_deviation_m"])
        stopped.append(rows[True]["stopped_share"])
    output = {
        "seeds": len(seeds),
        "scenarios": results,
        "speed_bias_sweep": {
            "bias_mps": sizes,
            "peak_deviation_m": sweep,
            "stopped_share": stopped,
        },
    }
    print(json.dumps(output, indent=2))
    if quick:
        return

    (ROOT / "results").mkdir(exist_ok=True)
    (ROOT / "results/results.json").write_text(json.dumps(output, indent=2) + "\n", newline="\n")
    folder = ROOT / "docs/figures"
    plt.rcParams.update({"figure.dpi": 130, "axes.spines.top": False, "axes.spines.right": False})

    figure, axes = plt.subplots(2, 3, figsize=(11, 7.2))
    for axis, (scenario, title) in zip(axes.flat, TITLES.items(), strict=True):
        plain = simulate(scenario, 1, defended=False)
        safe = simulate(scenario, 1, defended=True)
        axis.plot(*plain.target.T, color=GREY, ls="--", lw=1.5, label="Planned path")
        axis.plot(*plain.truth[:, :2].T, color=RED, lw=1.5, label="Without defence")
        axis.plot(*safe.truth[:, :2].T, color=BLUE, lw=1.8, label="With defence")
        axis.plot(*safe.truth[-1, :2], "s", color=BLUE, ms=7)
        axis.set_title(title, fontsize=11)
        axis.set_aspect("equal")
        axis.set_xlim(-6, 6)
        axis.set_ylim(-5, 5)
        axis.grid(alpha=0.2)
    for axis in axes[1]:
        axis.set_xlabel("x (m)")
    for axis in axes[:, 0]:
        axis.set_ylabel("y (m)")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    figure.legend(handles, labels, loc="upper center", ncol=3, frameon=False)
    figure.tight_layout(rect=(0, 0, 1, 0.95))
    figure.savefig(folder / "trajectories.png")

    figure, axis = plt.subplots(figsize=(6, 3.6))
    axis.plot(sizes, sweep["undefended"], "o-", color=RED, label="Without defence")
    axis.plot(sizes, sweep["defended"], "o-", color=BLUE, label="With defence")
    axis.set(
        xlabel="Speed bias added to odometry (m/s)", ylabel="Largest deviation while moving (m)"
    )
    axis.set_ylim(bottom=0)
    axis.grid(alpha=0.25)
    axis.legend(frameon=False)
    figure.tight_layout()
    figure.savefig(folder / "bias_sweep.png")


if __name__ == "__main__":
    main()
