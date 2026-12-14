#!/usr/bin/env python
"""Design question (b): how to solve for the rigid transform.

    python scripts/exp_solvers.py cap01_14pro
    python scripts/exp_solvers.py cap01_14pro cap02_tabletop1 --segment easy

Three solvers:

    plain Kabsch           closed-form least squares on every shared point
    RANSAC, no re-fit      the best 3-point hypothesis out of 256, returned as it is
    RANSAC + re-fit        the same, then Kabsch re-fitted on the inliers until the inlier
                           set stops changing (the default)

each under the default point filters and under "all tracked points" (no filtering), so
the table also shows how much the solver has to make up for missing filters. RANSAC
settings are the defaults (threshold 3 cm, 256 iterations, at least 6 inliers, seed 0).
Chaining is the default (keyframe, step 5).

Writes ``results/<capture>/design/solvers.csv``, ``solvers.md`` and ``solvers.png``; with
several captures also a pooled table in ``results/_pooled/design/``. The references
(pseudo-GT from 3D models, ARKit) are not ground truth.

All variants below were fixed before any result was looked at.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import experiments as ex  # noqa: E402
from dtp.filters import NO_FILTERS  # noqa: E402

SOLVERS = [("kabsch", "plain Kabsch", {"solver": {"method": "kabsch"}}),
           ("ransac_norefit", "RANSAC, no re-fit", {"solver": {"refit": False}}),
           ("ransac_refit", "RANSAC + re-fit", {})]
POINT_SETS = [("default_filters", "default filters", {}),
              ("all_points", "all tracked points", {"filters": dict(NO_FILTERS)})]
VARIANTS = [ex.Variant(f"{sid}__{pid}", f"{slabel}, {plabel}", ex.merge_overrides(p, s), pid)
            for pid, plabel, p in POINT_SETS for sid, slabel, s in SOLVERS]
BASELINE = "ransac_refit__default_filters"

INTRO = [
    "Design question (b): how to solve for the transform. Written by `scripts/exp_solvers.py`.", "",
    "Plain Kabsch, RANSAC without the final re-fit, and RANSAC with the re-fit on the inliers "
    "(default; threshold 3 cm, 256 iterations, seed 0), each with the default point filters and "
    "with all tracked points. Chaining: keyframe, step 5.",
]


def sections(rows: list[dict]) -> list[str]:
    columns = [("median points / pair", "median_points", 0), ("median inliers", "median_inliers", 0),
               ("median inlier ratio", "median_inlier_ratio", 3),
               ("median inlier residual mm", "median_residual_mm", 2),
               ("failed pairs", "n_failed_pairs", 0), ("failed frames", "failed_frames", 0),
               ("RPE 1 frame vs ARKit cm", "arkit__rpe_step_cm", 3),
               ("RPE 1 frame vs ARKit deg", "arkit__rpe_step_deg", 3)]
    return ["### Inliers, per-pair failures and frame-to-frame error", "",
            "A failed pair is one the solver could not solve (too few shared points, or no "
            "RANSAC consensus); its pose is extrapolated at constant velocity. Plain Kabsch "
            "uses every point, so its inlier ratio is 1 by definition and its residual is over "
            "all points. \"RPE 1 frame vs ARKit\" compares each frame-to-frame motion with the "
            "phone's odometry (a reference, not ground truth).", "",
            ex.long_table(rows, columns), ""]


def figure(rows: list[dict], path: Path) -> str:
    """Grouped bars: headline ATE of the three solvers per segment, one panel per point set."""
    reference, name, title = ex.headline(rows)
    table = {(r["segment"], r["variant"]): r for r in rows}
    segments = list(dict.fromkeys(r["segment"] for r in rows))
    fig, axes = ex.new_figure(1, len(POINT_SETS), 5.2 * len(POINT_SETS), 3.9)
    width = 0.8 / len(SOLVERS)
    for ax, (pid, plabel, _) in zip(axes[0], POINT_SETS):
        for k, (sid, slabel, _) in enumerate(SOLVERS):
            values = [ex.metric(table[(s, f"{sid}__{pid}")], reference, name) for s in segments]
            x = np.arange(len(segments)) + (k - (len(SOLVERS) - 1) / 2) * width
            bars = ax.bar(x, [0.0 if v is None else v for v in values], width * 0.9,
                          color=ex.COLOURS[k], label=slabel)
            ax.bar_label(bars, labels=["-" if v is None else f"{v:.1f}" for v in values],
                         fontsize=7, color=ex.INK, padding=2)
        ax.set_xticks(np.arange(len(segments)), segments)
        ax.set_title(plabel, fontsize=10)
        ax.set_xlabel("segment", fontsize=9)
        ax.set_ylabel(title, fontsize=9)
        ex.style_axis(ax)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=len(SOLVERS), fontsize=8, frameon=False,
               bbox_to_anchor=(0.5, -0.03))
    fig.suptitle("How to solve: plain Kabsch vs RANSAC without and with the inlier re-fit",
                 fontsize=10, color=ex.INK)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    ex.save_figure(fig, path)
    return (f"Figure: {title} for the three solvers, with the default filters (left) and with "
            f"all tracked points (right); the two panels have different vertical scales. The reference is not ground truth.")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    ex.add_arguments(parser)
    args = parser.parse_args(argv)
    rows = []
    for data, references in ex.iter_segments(args.captures, args.segment):
        rows += ex.run_variants(data, references, VARIANTS, log=print)[0]
    if not rows:
        print("nothing was run")
        return 1
    ex.write_outputs(rows, "solvers", "How to solve for the transform", VARIANTS, BASELINE, INTRO,
                     sections, figure)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
