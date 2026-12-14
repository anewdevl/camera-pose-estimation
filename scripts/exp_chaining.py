#!/usr/bin/env python
"""Design question (c): how to chain relative poses, and how much the trajectory drifts.

    python scripts/exp_chaining.py cap01_14pro
    python scripts/exp_chaining.py cap01_14pro cap02_tabletop1 --segment easy

    consecutive      every frame is solved against the previous one; 449 small steps are
                     multiplied together, so every small error stays in the chain
    keyframe, k=5    every frame is solved against the last keyframe (frames 0, 5, 10, ...);
                     only the keyframe-to-keyframe steps accumulate (the default)
    keyframe, k=3 / k=10   a sensitivity check of the keyframe step, NOT tuning: the
                     default stays 5 whatever these rows show

Filters and solver are the defaults. Drift is measured as in ``dtp.metrics.drift``: the
estimate is aligned to the reference on the first second only, and the error after that
is reported at the last frame (cm, degrees, and % of the reference path length) and as
a curve over time.

Writes ``results/<capture>/design/chaining.csv``, ``chaining.md``, ``chaining.png`` and
``chaining_drift_curves.csv``; with several captures also a pooled table in
``results/_pooled/design/``. The references (pseudo-GT from 3D models, ARKit) are not
ground truth.

All variants below were fixed before any result was looked at.
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import experiments as ex  # noqa: E402
from dtp import io  # noqa: E402

VARIANTS = [
    ex.Variant("consecutive", "consecutive pairs", {"chaining": {"mode": "consecutive"}}, "main"),
    ex.Variant("keyframe_5", "keyframe, step 5 (default)", {}, "main"),
    ex.Variant("keyframe_3", "keyframe, step 3 (sensitivity)",
               {"chaining": {"mode": "keyframe", "kf_step": 3}}, "sensitivity"),
    ex.Variant("keyframe_10", "keyframe, step 10 (sensitivity)",
               {"chaining": {"mode": "keyframe", "kf_step": 10}}, "sensitivity"),
]
BASELINE = "keyframe_5"
POOLED_MEASURES = [("ATE vs primary pseudo-GT, Sim3 (cm)", "primary", "ate_sim3_cm"),
                   ("drift vs primary pseudo-GT (% of path)", "primary", "drift_pct"),
                   ("ATE vs ARKit, SE3 (cm)", "arkit", "ate_se3_cm"),
                   ("drift vs ARKit (% of path)", "arkit", "drift_pct")]

INTRO = [
    "Design question (c): how to chain poses, and drift. Written by `scripts/exp_chaining.py`.", "",
    "Consecutive-pair chaining against keyframe chaining (step 5, the default). The rows marked "
    "\"sensitivity\" vary the keyframe step to show how much the answer depends on it; they are "
    "not a tuning sweep and the default is not changed by them. Filters and solver: defaults. "
    "Drift: the estimate is aligned to the reference on the first second only; the error at "
    "the last frame is given in cm, in degrees and as a percentage of the reference path length.",
]


def sections(rows: list[dict]) -> list[str]:
    out = []
    primary = next((r["primary_ref"] for r in rows if r["primary_ref"]), "")
    for ref in ([primary] if primary else []) + ["arkit"]:
        note = "SE3, scale 1" if ref == "arkit" else "scale from the whole-trajectory Sim3 fit"
        for name, title, digits in (("drift_pct", "end-point drift, % of path length", 2),
                                    ("drift_final_cm", "end-point translation drift, cm", 2),
                                    ("drift_final_deg", "end-point rotation drift, deg", 2)):
            out += [f"### Drift vs `{ref}` (a reference, not ground truth; first-second alignment, "
                    f"{note}): {title}", "", ex.matrix_table(rows, VARIANTS, ref, name, BASELINE, digits), ""]
    columns = [("failed pairs", "n_failed_pairs", 0), ("median points / pair", "median_points", 0),
               ("median inlier ratio", "median_inlier_ratio", 3),
               ("RPE 1 frame vs ARKit cm", "arkit__rpe_step_cm", 3),
               ("RPE 1 s vs ARKit cm", "arkit__rpe_1s_cm", 2)]
    out += ["### Pairs", "", ex.long_table(rows, columns), ""]
    return out


def make_figure(curves: dict):
    """``curves[(capture, segment)][reference][variant]`` -> the figure callback of one capture."""

    def figure(rows: list[dict], path: Path) -> str | None:
        capture = rows[0]["capture"]
        segments = list(dict.fromkeys(r["segment"] for r in rows))
        primary = next((r["primary_ref"] for r in rows if r["primary_ref"]), "")
        references = ([primary] if primary else []) + ["arkit"]
        fig, axes = ex.new_figure(len(references), len(segments), 4.2 * len(segments),
                                  3.0 * len(references), sharex=True)
        for i, ref in enumerate(references):
            for j, segment in enumerate(segments):
                ax = axes[i, j]
                for k, variant in enumerate(VARIANTS):
                    curve = curves[(capture, segment)].get(ref, {}).get(variant.name)
                    if curve is None:
                        continue
                    main = variant.group == "main"
                    ax.plot(curve["time_s"], curve["trans_err_cm"], color=ex.COLOURS[k],
                            linewidth=2 if main else 1.2, linestyle="-" if main else "--",
                            label=variant.label)
                kind = "ARKit, SE3" if ref == "arkit" else f"pseudo-GT {ref}"
                ax.set_title(f"{segment}: vs {kind}", fontsize=10)
                ax.set_ylim(bottom=0)
                if i == len(references) - 1:
                    ax.set_xlabel("time since segment start (s)", fontsize=9)
                if j == 0:
                    ax.set_ylabel("translation error (cm)", fontsize=9)
                ex.style_axis(ax)
        handles, labels = axes[0, 0].get_legend_handles_labels()
        fig.legend(handles, labels, loc="lower center", ncol=len(VARIANTS), fontsize=8, frameon=False,
                   bbox_to_anchor=(0.5, -0.02))
        fig.suptitle("Drift over time: error after aligning on the first second only "
                     "(references are not ground truth)", fontsize=10, color=ex.INK)
        fig.tight_layout(rect=(0, 0.04, 1, 0.97))
        ex.save_figure(fig, path)
        return ("Figure: translation error over time after aligning each trajectory to the "
                "reference on the first second only. Solid lines: the two chaining modes compared; "
                "dashed: keyframe-step sensitivity. The pseudo-GT has a pose about every 10th frame, "
                "ARKit every frame. Neither is ground truth.")

    return figure


def write_curves(curves: dict) -> None:
    """One long CSV per capture with the drift curves behind the figure."""
    captures = dict.fromkeys(capture for capture, _ in curves)
    for capture in captures:
        path = io.results_dir(capture) / "design" / "chaining_drift_curves.csv"
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["capture", "segment", "reference", "variant", "time_s",
                             "trans_err_cm", "rot_err_deg"])
            for (cap, segment), by_ref in curves.items():
                if cap != capture:
                    continue
                for ref, by_variant in by_ref.items():
                    for variant, c in by_variant.items():
                        for t, e, r in zip(c["time_s"], c["trans_err_cm"], c["rot_err_deg"]):
                            writer.writerow([cap, segment, ref, variant, f"{t:.4f}", f"{e:.4f}", f"{r:.4f}"])
        print(f"wrote {path}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    ex.add_arguments(parser)
    args = parser.parse_args(argv)
    rows, curves = [], {}
    for data, references in ex.iter_segments(args.captures, args.segment):
        segment_rows, trajectories = ex.run_variants(data, references, VARIANTS, log=print)
        rows += segment_rows
        primary = segment_rows[0]["primary_ref"]
        shown = {name: ref for name, ref in references.items() if name in (primary, "arkit")}
        curves[(data.capture, data.segment)] = {
            name: {variant: ex.drift_curve(T_wc, data.frame_idx, data.timestamps, ref)
                   for variant, T_wc in trajectories.items()}
            for name, ref in shown.items()}
    if not rows:
        print("nothing was run")
        return 1
    ex.write_outputs(rows, "chaining", "How to chain poses", VARIANTS, BASELINE, INTRO, sections,
                     make_figure(curves), POOLED_MEASURES)
    write_curves(curves)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
