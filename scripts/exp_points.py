#!/usr/bin/env python
"""Design question (a): which points to use.

    python scripts/exp_points.py cap01_14pro
    python scripts/exp_points.py cap01_14pro cap02_tabletop1 --segment easy

Compares "all tracked points" with filtering by tracker visibility/confidence, valid
depth range, LiDAR confidence and distance from depth discontinuities, in three ways:

    ladder         add one filter at a time: F0 all tracked -> F1 +visibility -> F2 +depth
                   range -> F3 +LiDAR confidence -> F4 +edge guard (= the default) -> F5
                   +edge band
    leave-one-out  the default set (F4) with one filter switched off, which shows what
                   each filter contributes when the others are present
    add-on         the default set plus the raw tracker-confidence filter

Every variant is run twice: with the default solver (RANSAC-Kabsch + inlier re-fit) and
with plain Kabsch, because filtering matters most when nothing rejects outliers.
Chaining is the default (keyframe, step 5) throughout.

Writes ``results/<capture>/design/points.csv``, ``points.md`` and ``points.png``; with
several captures also a pooled table in ``results/_pooled/design/``. The references
(pseudo-GT from 3D models, ARKit) are not ground truth.

All variants and thresholds below were fixed before any result was looked at; the
thresholds are those of ``configs/default.json`` and ``dtp/filters.py``.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import experiments as ex  # noqa: E402
from dtp.filters import EDGE_BAND_M, TRACK_CONF_MIN  # noqa: E402

# Filter settings, as overrides of the default "filters" block. Switching a filter off:
OFF = dict(visibility={"visibility": False},
           depth_range={"depth_min": None, "depth_max": None},
           lidar_confidence={"lidar_conf_min": None},
           edge_guard={"edge_tol": None})
ALL_OFF = {key: value for part in OFF.values() for key, value in part.items()}


def _without(*names: str) -> dict:
    return {key: value for name in names for key, value in OFF[name].items()}


FILTER_SETS = [  # (id, label, group, filters override)
    ("F0_all_tracked", "F0 all tracked points", "ladder", ALL_OFF),
    ("F1_visibility", "F1 +visibility/confidence flag", "ladder",
     _without("depth_range", "lidar_confidence", "edge_guard")),
    ("F2_depth_range", "F2 +depth range", "ladder", _without("lidar_confidence", "edge_guard")),
    ("F3_lidar_conf", "F3 +LiDAR confidence", "ladder", _without("edge_guard")),
    ("F4_edge_guard", "F4 +edge guard (default)", "ladder", {}),
    ("F5_edge_band", "F5 +edge band 10 cm", "ladder", {"edge_band_m": EDGE_BAND_M}),
    ("L_no_visibility", "default without visibility", "leave_one_out", _without("visibility")),
    ("L_no_depth_range", "default without depth range", "leave_one_out", _without("depth_range")),
    ("L_no_lidar_conf", "default without LiDAR confidence", "leave_one_out",
     _without("lidar_confidence")),
    ("L_no_edge_guard", "default without edge guard", "leave_one_out", _without("edge_guard")),
    ("A_raw_conf", f"default +raw confidence > {TRACK_CONF_MIN}", "add_on",
     {"track_conf_min": TRACK_CONF_MIN}),
]
SOLVERS = [("ransac", "RANSAC+refit", {}), ("kabsch", "plain Kabsch", {"solver": {"method": "kabsch"}})]
VARIANTS = [ex.Variant(f"{fid}__{sid}", f"{flabel}, {slabel}", ex.merge_overrides({"filters": f}, s),
                       f"{group}/{sid}")
            for sid, slabel, s in SOLVERS for fid, flabel, group, f in FILTER_SETS]
BASELINE = "F4_edge_guard__ransac"
LADDER = [fid for fid, _, group, _ in FILTER_SETS if group == "ladder"]

INTRO = [
    "Design question (a): which points to use. Written by `scripts/exp_points.py`.", "",
    "Ladder F0..F5 adds one filter at a time (F4 is the default pipeline setting); the "
    "leave-one-out rows remove one filter from the default set; the add-on row adds the raw "
    "tracker-confidence filter. Each filter set is run with the default solver (RANSAC-Kabsch "
    "with inlier re-fit) and with plain Kabsch. Chaining: keyframe, step 5. "
    "\"kept %\" is the share of the \"all tracked\" observations (started, inside the image, "
    "valid depth) that the filter set lets through.",
]


def sections(rows: list[dict]) -> list[str]:
    columns = [("kept %", "kept_pct", 1), ("median points / pair", "median_points", 0),
               ("median inlier ratio", "median_inlier_ratio", 3), ("failed pairs", "n_failed_pairs", 0),
               ("ATE primary pseudo-GT Sim3 cm", "primary:ate_sim3_cm", 2),
               ("ATE ARKit SE3 cm", "arkit__ate_se3_cm", 2)]
    return ["### Observations kept, points per pair and failures", "",
            "The inlier ratio of plain Kabsch is 1 by definition (it uses every point).", "",
            ex.long_table(rows, columns), ""]


def figure(rows: list[dict], path: Path) -> str:
    """Ladder: headline ATE per segment for both solvers, and the share of observations kept."""
    reference, name, title = ex.headline(rows)
    table = {(r["segment"], r["variant"]): r for r in rows}
    segments = list(dict.fromkeys(r["segment"] for r in rows))
    fig, axes = ex.new_figure(1, 3, 13.0, 3.8)
    axes[0, 1].sharey(axes[0, 0])
    ticks = [fid.split("_")[0] for fid in LADDER]
    panels = [("ransac", "RANSAC-Kabsch + re-fit (default solver)"), ("kabsch", "plain Kabsch")]
    for ax, (sid, panel_title) in zip(axes[0], panels):
        for k, segment in enumerate(segments):
            values = [ex.metric(table[(segment, f"{fid}__{sid}")], reference, name) for fid in LADDER]
            ax.plot(ticks, [np_nan(v) for v in values], marker="o", markersize=6, linewidth=2,
                    color=ex.COLOURS[k % len(ex.COLOURS)], label=segment)
        ex.log_axis(ax)
        ax.set_title(panel_title, fontsize=10)
        ax.set_ylabel(title + ", log scale", fontsize=9)
        ax.set_xlabel("filter ladder (each step adds one filter)", fontsize=9)
        ex.style_axis(ax)
        ax.legend(title="segment", fontsize=8, title_fontsize=8, frameon=False)
    ax = axes[0, 2]
    for k, segment in enumerate(segments):
        ax.plot(ticks, [table[(segment, f"{fid}__ransac")]["kept_pct"] for fid in LADDER], marker="o",
                markersize=6, linewidth=2, color=ex.COLOURS[k % len(ex.COLOURS)], label=segment)
    ax.set_ylim(0, 105)
    ax.set_title("observations kept", fontsize=10)
    ax.set_ylabel("% of all tracked observations", fontsize=9)
    ax.set_xlabel("filter ladder", fontsize=9)
    ex.style_axis(ax)
    ax.legend(title="segment", fontsize=8, title_fontsize=8, frameon=False)
    fig.suptitle("Which points: F0 all tracked, F1 +visibility, F2 +depth range, F3 +LiDAR confidence, "
                 "F4 +edge guard (default), F5 +edge band", fontsize=10, color=ex.INK)
    fig.tight_layout()
    ex.save_figure(fig, path)
    return (f"Figure: {title} along the filter ladder for the two solvers (same log axis in "
            f"both panels), and the share of observations each step keeps. "
            f"The reference is not ground truth.")


def np_nan(value: float | None) -> float:
    return float("nan") if value is None else value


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
    ex.write_outputs(rows, "points", "Which points to use", VARIANTS, BASELINE, INTRO, sections, figure)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
