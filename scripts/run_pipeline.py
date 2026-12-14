#!/usr/bin/env python
"""Run the pose pipeline on a capture and evaluate it against the available references.

    python scripts/run_pipeline.py cap01_14pro
    python scripts/run_pipeline.py cap01_14pro --segment hard --config my.json

For each segment this writes ``results/<capture>/<segment>/traj_<tag>.npz`` and
``metrics_<tag>.json``, and one table ``results/<capture>/summary_<tag>.md``. ``<tag>``
is the config file's name (``default`` without ``--config``).

The references are pseudo ground truth from 3D models (Pi3X, VGGT, MapAnything; compared
after Sim3 alignment) and the phone's own ARKit odometry (SE3 and Sim3). None of them is
ground truth. References that are not in the cache are skipped with a message.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import io  # noqa: E402
from dtp.pipeline import (evaluate, load_config, load_references, load_segment,  # noqa: E402
                          run_on_data, save_result)

HEADER = ("| segment | reference | alignment | frames | ATE cm | RPE step cm | RPE step deg | "
          "RPE 1 s cm | RPE 1 s deg | drift % of path | scale | metric factor | units |\n"
          "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|")


def _num(value, digits: int = 2) -> str:
    return "-" if value is None else f"{value:.{digits}f}"


def table_rows(segment: str, metrics: dict) -> list[str]:
    """Markdown rows (one per reference and alignment) for one segment."""
    rows = []
    for name, entry in metrics.items():
        for mode in ("se3", "sim3"):
            if mode not in entry:
                continue
            m = entry[mode]
            step, second = m["rpe_step"] or {}, m["rpe_1s"] or {}
            rows.append(f"| {segment} | {name} | {mode} | {m['n_frames']} | {_num(m['ate_rmse_cm'])} | "
                        f"{_num(step.get('trans_rmse_cm'))} | {_num(step.get('rot_rmse_deg'), 3)} | "
                        f"{_num(second.get('trans_rmse_cm'))} | {_num(second.get('rot_rmse_deg'), 3)} | "
                        f"{_num(m['drift']['final_trans_pct'])} | {_num(m['scale'], 4)} | "
                        f"{_num(m['metric_scale'], 4)} | {m['translation_units']} |")
    return rows


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", help="capture name (configs/<capture>.json)")
    parser.add_argument("--segment", default=None, help="one segment (default: all)")
    parser.add_argument("--config", type=Path, default=None,
                        help="pipeline config JSON, merged over configs/default.json")
    args = parser.parse_args(argv)

    capture_cfg = io.load_capture_config(args.capture)
    name = capture_cfg["name"]
    cfg = load_config(args.config)
    tag = args.config.stem if args.config else "default"
    segments = [args.segment] if args.segment else io.segment_names(capture_cfg)

    rows, run_lines = [], []
    for segment in segments:
        try:
            data = load_segment(name, segment, cfg)
        except FileNotFoundError as exc:
            print(f"[{segment}] skipped: {exc}")
            continue
        result = run_on_data(data, cfg)
        references = load_references(name, segment, data)
        if not any(ref.kind == "pseudo_gt" for ref in references.values()):
            print(f"[{segment}] no pseudo-GT in {io.cache_dir(name, segment)}: "
                  f"evaluating against ARKit only")
        metrics = evaluate(result, references)
        folder = save_result(result, metrics, tag)
        rows += table_rows(segment, metrics)
        run_lines.append(f"| {segment} | {len(result.frame_idx)} | {result.info['n_failed_pairs']} | "
                         f"{result.info['median_inliers']:.0f} | {100 * result.kept['combined']:.1f} |")
        print(f"[{segment}] {len(result.frame_idx)} frames, {result.info['n_failed_pairs']} failed "
              f"pairs, median inliers {result.info['median_inliers']:.0f} -> {folder}")
    if not rows:
        print("nothing was run")
        return 1

    summary = io.results_dir(name) / f"summary_{tag}.md"
    summary.write_text("\n".join([
        f"# {name}: pipeline results, config `{tag}`", "",
        "Written by `scripts/run_pipeline.py`. Errors are RMSE. \"RPE step\" is the relative pose",
        "error between neighbouring reference samples (about 10 frames apart for the sampled",
        "pseudo-GT, 1 frame for ARKit), \"RPE 1 s\" over about one second. \"drift\" is the end-point translation error as",
        "a percentage of the path length after aligning on the first second only. \"scale\" is the",
        "fitted Sim3 scale, our trajectory -> reference (1 for SE3).", "",
        "Units: our trajectory is aligned onto the reference and the error is measured in the",
        "reference's frame. \"metric factor\" turns that into centimetres: 1 for a metric",
        "reference; for a reference without metric scale (Pi3X, VGGT) the Sim3 scale that maps",
        "it onto the phone's ARKit poses. It belongs to the reference, not to our trajectory.",
        "Such a reference is therefore independent of ARKit in shape but not in scale. Where the",
        "units column says \"reference (non-metric)\" no metric poses were available and the",
        "values are in the reference's own units.",
        "Caveat for the `mapanything_*` rows: \"metres\" is what that model declares, not something",
        "checked here. On the close-range tabletop clips its poses are far from metric (the scale",
        "that maps `mapanything_k` onto ARKit is 0.11 to 0.22 on cap02 to cap04, i.e. 4.5 to 9.4",
        "times off; cross rows of `evaluation/metrics.csv`), so those rows are not centimetres",
        "in any useful sense there.", "",
        "**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are poses",
        "predicted by 3D models on about every 10th frame (pseudo ground truth); `arkit` is the",
        "phone's own visual-inertial odometry.", "",
        HEADER, *rows, "",
        "| segment | frames | failed pairs | median inliers | observations kept by the filters % |",
        "|---|---:|---:|---:|---:|", *run_lines, ""]))
    print(f"wrote {summary}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
