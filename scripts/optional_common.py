"""Shared table / figure helpers of the optional-item experiments (``exp_depth.py``,
``exp_trackers.py``, ``exp_icp.py``). Not a command-line script.

Every experiment produces one row per (segment, variant) with the same pose columns:

    ate_pgt_cm            ATE (RMSE) after Sim3 alignment to the primary pseudo-GT (Pi3X)
    rpe_step_cm / _deg    RPE between neighbouring pseudo-GT samples (about 10 frames)
    rpe_1s_cm / _deg      RPE over about one second
    ate_<other>_cm        the same ATE against every other pseudo-GT in the cache
    ate_arkit_se3_cm      ATE after rigid (SE3) alignment to ARKit: scale errors count
    ate_arkit_sim3_cm     ATE after Sim3 alignment to ARKit: scale is fitted away
    scale_arkit           that fitted scale, trajectory -> ARKit. It is a size ratio only
                          when the two paths have the same shape (then above 1 = our path
                          is shorter than ARKit's). On the close-range tabletop clips the
                          step lengths are within 2 % of ARKit's and under-recovered
                          rotation lowers the scale (``SCALE_NOTE``)

Errors are measured in the reference's frame after aligning the trajectory onto it and
are in centimetres: a non-metric pseudo-GT is given its unit by one factor per reference
(its Sim3 scale onto ARKit), the same for every variant; see
``dtp.metrics.evaluate_trajectory``.

Pseudo-GT (poses predicted by a 3D model on sampled frames) and ARKit (the phone's own
visual-inertial odometry) are references, **not ground truth**.
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np

from dtp import io
from dtp.pipeline import PRIMARY_REFERENCE, Result, evaluate

REFERENCE_NOTE = (
    "**The references are not ground truth.** `pgt` columns compare with the Pi3X pseudo-GT "
    "(poses predicted by a 3D model on about every 10th frame) after Sim3 alignment; `ARKit` "
    "is the phone's own visual-inertial odometry. With three segments nothing here is a "
    "significance claim: read the per-segment values and the wins / losses.")


SCALE_NOTE = (
    "`scale vs ARKit` is the Sim3 scale that maps the run's trajectory onto ARKit's. It is a size "
    "ratio only when the two paths have the same shape: with depth that is wrong by a constant "
    "factor the path is that factor too long or too short and the scale shows it (below 1 = the "
    "path must be shrunk). It must not be read that way when the shapes differ. On the close-range "
    "tabletop clips (cap02, cap03) the default run's step lengths are within 2 % of ARKit's, but "
    "too little rotation is recovered, which bends the orbit into a wider arc, and the Sim3 fit "
    "then shrinks it: the scale is below 1 although the steps are not too long "
    "(`notes/verification.md`, 6a).")


def parser(doc: str) -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("capture", help="capture name (configs/<capture>.json)")
    p.add_argument("--segments", nargs="+", default=None, help="default: every segment")
    return p


def segments_of(capture_cfg: dict, wanted: list[str] | None) -> list[str]:
    names = io.segment_names(capture_cfg)
    unknown = set(wanted or []) - set(names)
    if unknown:
        raise SystemExit(f"unknown segments {sorted(unknown)}; {capture_cfg['name']} has {names}")
    return [s for s in names if wanted is None or s in wanted]


def out_dir(capture: str) -> Path:
    folder = io.results_dir(capture) / "optional"
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def pose_columns(result: Result, references: dict) -> dict:
    """The pose columns listed in the module docstring (None where a reference is missing)."""
    metrics = evaluate(result, references)
    row = dict(ate_pgt_cm=None, rpe_step_cm=None, rpe_step_deg=None, rpe_1s_cm=None, rpe_1s_deg=None)
    if PRIMARY_REFERENCE in metrics:
        m = metrics[PRIMARY_REFERENCE]["sim3"]
        row["ate_pgt_cm"] = m["ate_rmse_cm"]
        for key in ("rpe_step", "rpe_1s"):
            if m[key] is not None:
                row[f"{key}_cm"], row[f"{key}_deg"] = m[key]["trans_rmse_cm"], m[key]["rot_rmse_deg"]
    for name, m in metrics.items():
        if m["kind"] == "pseudo_gt" and name != PRIMARY_REFERENCE:
            row[f"ate_{name}_cm"] = m["sim3"]["ate_rmse_cm"]
    arkit = metrics.get("arkit")
    row["ate_arkit_se3_cm"] = arkit["se3"]["ate_rmse_cm"] if arkit else None
    row["ate_arkit_sim3_cm"] = arkit["sim3"]["ate_rmse_cm"] if arkit else None
    row["scale_arkit"] = arkit["sim3"]["scale"] if arkit else None
    return row


def chain_columns(result: Result) -> dict:
    """GT-free health numbers of one run: failed pairs, inliers, points per frame."""
    pairs = result.info["pairs"]
    solved = [p for p in pairs if not p["failed"]]
    return dict(failed_pairs=result.info["n_failed_pairs"],
                median_inliers=result.info["median_inliers"],
                median_inlier_ratio=float(np.median([p["inlier_ratio"] for p in solved])) if solved else None,
                median_points_per_frame=float(np.median(result.valid.sum(axis=1))),
                min_points_per_frame=int(result.valid.sum(axis=1).min()))


def fmt(value, digits: int = 2) -> str:
    if value is None or (isinstance(value, float) and not np.isfinite(value)):
        return "n/a"
    if isinstance(value, (bool, str)):
        return str(value)
    if isinstance(value, (int, np.integer)):
        return str(int(value))
    return f"{value:.{digits}f}"


def write_csv(rows: list[dict], path: Path) -> None:
    keys: list[str] = []
    for row in rows:
        keys += [k for k in row if k not in keys]
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def md_table(rows: list[dict], columns: list[tuple[str, str, int]]) -> str:
    """Markdown table; ``columns`` = (row key, header, digits). The first two are text."""
    head = "| " + " | ".join(h for _, h, _ in columns) + " |"
    rule = "|" + "|".join("---" if i < 2 else "---:" for i in range(len(columns))) + "|"
    body = ["| " + " | ".join(fmt(row.get(k), d) for k, _, d in columns) + " |" for row in rows]
    return "\n".join([head, rule, *body])


def wins_losses(rows: list[dict], baseline: str, key: str) -> list[dict]:
    """Per variant: on how many segments ``key`` is lower / higher than the baseline's."""
    base = {r["segment"]: r.get(key) for r in rows if r["variant"] == baseline}
    out = []
    for variant in dict.fromkeys(r["variant"] for r in rows):
        if variant == baseline:
            continue
        pairs = [(r.get(key), base.get(r["segment"])) for r in rows if r["variant"] == variant]
        pairs = [(v, b) for v, b in pairs if v is not None and b is not None]
        out.append(dict(variant=variant, metric=key, segments=len(pairs),
                        wins=sum(v < b for v, b in pairs), losses=sum(v > b for v, b in pairs),
                        mean_change_pct=float(np.mean([100.0 * (v - b) / b for v, b in pairs]))
                        if pairs else None))
    return out


def wins_table(rows: list[dict], baseline: str, keys: list[tuple[str, str]]) -> str:
    """Markdown: wins / losses of every variant against ``baseline`` for several metrics."""
    lines = [f"| variant vs `{baseline}` | " + " | ".join(f"{h}: wins / losses (mean change)" for _, h in keys) + " |",
             "|---|" + "---|" * len(keys)]
    table = {key: {w["variant"]: w for w in wins_losses(rows, baseline, key)} for key, _ in keys}
    for variant in dict.fromkeys(r["variant"] for r in rows):
        if variant == baseline:
            continue
        cells = []
        for key, _ in keys:
            w = table[key][variant]
            cells.append("n/a" if not w["segments"] else
                         f"{w['wins']} / {w['losses']} of {w['segments']} ({w['mean_change_pct']:+.0f} %)")
        lines.append(f"| {variant} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def bar_figure(rows: list[dict], panels: list[tuple[str, str]], path: Path, title: str,
               log: bool = False) -> None:
    """Grouped bars: one panel per metric, one group per segment, one bar per variant."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    segments = list(dict.fromkeys(r["segment"] for r in rows))
    variants = list(dict.fromkeys(r["variant"] for r in rows))
    fig, axes = plt.subplots(1, len(panels), figsize=(5.2 * len(panels), 3.8), squeeze=False)
    width = 0.8 / len(variants)
    for ax, (key, label) in zip(axes[0], panels):
        for j, variant in enumerate(variants):
            values = [next((r.get(key) for r in rows if r["segment"] == s and r["variant"] == variant), None)
                      for s in segments]
            heights = [np.nan if v is None else v for v in values]
            ax.bar(np.arange(len(segments)) + (j - (len(variants) - 1) / 2) * width, heights, width,
                   label=variant)
        ax.set_xticks(np.arange(len(segments)), segments)
        ax.set_ylabel(label)
        if log:
            ax.set_yscale("log")
        ax.grid(axis="y", alpha=0.3)
    axes[0][0].legend(fontsize=7)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
