#!/usr/bin/env python3
"""Collect immutable fixed-distance reports and export a comparison figure."""
import argparse
import csv
import json
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/vslam-accuracy-mpl")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    reports = list(args.directory.glob("*/evaluation_1m.json"))
    default = args.directory / "default_after_changes_1m.json"
    if default.exists():
        reports.append(default)
    rows = []
    for path in reports:
        evaluation = json.loads(path.read_text())
        data = evaluation
        if "translation_rpe_percent" not in data:
            diagnostic = path.parent / "diagnostic_covered_1m.json"
            if not diagnostic.exists():
                continue
            data = json.loads(diagnostic.read_text())
        if "translation_rpe_percent" not in data:
            continue
        rows.append({"name": path.parent.name if path != default else "default_after_changes",
                     "complete": evaluation.get("complete", False),
                     "passed": evaluation.get("passed", False),
                     "diagnostic_only": data.get("diagnostic_only", False),
                     "valid_frames": evaluation["valid_frames"],
                     "segments": data["translation_rpe_percent"]["samples"],
                     "translation_percent": data["translation_rpe_percent"]["rmse"],
                     "rotation_deg_per_m": data["rotation_rpe_deg_per_m"]["rmse"],
                     "report": str(path.resolve())})
    rows.sort(key=lambda row: row["translation_percent"])
    if not rows:
        raise ValueError("No scored fixed-distance reports")
    output = args.directory / "comparison"
    with output.with_suffix(".csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    report = {"translation_limit_percent": .5, "rotation_limit_deg_per_m": .001,
              "scale_alignment": False, "runs": rows}
    output.with_suffix(".json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    labels = [row["name"].replace("_", " ") + (" [incomplete]" if not row["complete"] else "") for row in rows]
    colors = ["#327ca5" if row["complete"] else "#999999" for row in rows]
    fig, axes = plt.subplots(1, 2, figsize=(13, max(5, len(rows) * .42)), sharey=True)
    for ax, field, limit, title in ((axes[0], "translation_percent", .5, "Translation RPE RMSE (%)"),
                                    (axes[1], "rotation_deg_per_m", .001, "Rotation RPE RMSE (deg/m)")):
        y = np.arange(len(rows))
        values = [row[field] for row in rows]
        ax.barh(y, values, color=colors, height=.65)
        ax.axvline(limit, color="#b43b3b", linestyle="--", linewidth=1.5, label="Required limit")
        ax.set_xscale("log")
        ax.set_xlim(limit * .5, max(values) * 1.6)
        ax.set_title(title)
        ax.grid(axis="x", alpha=.2)
        ax.set_axisbelow(True)
        for i, value in enumerate(values):
            ax.text(value * 1.035, i, format(value, ".4f"), va="center", fontsize=8)
        ax.legend(loc="lower left", fontsize=8)
    axes[0].set_yticks(np.arange(len(rows)))
    axes[0].set_yticklabels(labels, fontsize=8)
    axes[0].invert_yaxis()
    count = sum(row["passed"] for row in rows)
    fig.suptitle("Exact 1 m segments; completeness required separately; " +
                 (str(count) + " passing runs" if count else "no passing run"), fontsize=11)
    fig.tight_layout()
    fig.savefig(output.with_suffix(".png"), dpi=170)
    fig.savefig(output.with_suffix(".pdf"))
    plt.close(fig)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
