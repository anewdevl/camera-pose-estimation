#!/usr/bin/env python
"""Optional items: PromptDA refinement of the LiDAR depth, and a monocular depth baseline
(Video Depth Anything), each run through the default pipeline and compared with LiDAR.

    python scripts/exp_depth.py cap01_14pro [--segments easy hard]

Only the depth changes; tracks, filters, solver and chaining are the default setting.
Variants, declared before any result was seen:

    lidar               the default: the phone's LiDAR depth and its confidence map
    promptda            PromptDA depth; a model has no confidence map, so the
                        LiDAR-confidence filter does nothing (more points survive)
    promptda+lidarconf  PromptDA depth, but points are still filtered by the LiDAR
                        confidence at their pixel (same selection rule as `lidar`)
    vda_raw             Video Depth Anything (metric model) as it comes out: the only
                        purely monocular variant
    vda_clip            vda_raw times ONE scale per clip fitted to the LiDAR
    vda_frame           vda_raw times one scale per frame fitted to the LiDAR
    vda_frame_affine    vda_raw with a scale and a shift per frame fitted to the LiDAR
    vda_large_raw, vda_large_clip, vda_large_frame
                        the same three for the Large (ViT-L) metric model; added after the
                        Base results, to check that they are not a property of the small model

``vda_*`` is the Base (ViT-B) metric model. The aligned VDA variants use the LiDAR, so they
are not monocular baselines. No VDA variant uses a confidence map. Model depth is read from
``cache/<capture>/<segment>/`` ``depth_promptda``, ``depth_vda`` and ``depth_vda_large``; a
missing folder skips its variants with a message.

Writes ``results/<capture>/optional/depth.csv`` (pose), ``depth_accuracy.csv`` (each source
against the LiDAR), ``depth.md`` and ``depth.png``.
"""
from __future__ import annotations

import dataclasses
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

import optional_common as oc  # noqa: E402
from dtp import depth_sources, io  # noqa: E402
from dtp.pipeline import SegmentData, load_references, load_segment, run_on_data  # noqa: E402

PROMPTDA = "depth_promptda"
BASELINE = "lidar"
# model-depth folder -> (name of the raw variant, {aligned variant: alignment mode})
VDA_MODELS = {
    "depth_vda": ("vda_raw", {"vda_clip": "clip", "vda_frame": "frame", "vda_frame_affine": "frame_affine"}),
    "depth_vda_large": ("vda_large_raw", {"vda_large_clip": "clip", "vda_large_frame": "frame"}),
}
USES_LIDAR = {"lidar": "yes (it is the LiDAR)", "promptda": "yes (LiDAR is the model's prompt)",
              "promptda+lidarconf": "yes (prompt and confidence filter)", "vda_raw": "no",
              "vda_clip": "yes (1 scale per clip)", "vda_frame": "yes (1 scale per frame)",
              "vda_frame_affine": "yes (scale + shift per frame)", "vda_large_raw": "no",
              "vda_large_clip": "yes (1 scale per clip)", "vda_large_frame": "yes (1 scale per frame)"}


def load_variants(capture: str, segment: str) -> tuple[SegmentData, dict[str, SegmentData], dict]:
    """The LiDAR segment, ``{variant: data}`` for every variant that can be built, and the
    per-frame alignment found for each aligned VDA variant."""
    lidar = load_segment(capture, segment)
    limits = lidar.capture_cfg.get("depth", {})
    min_conf, max_depth = int(limits.get("min_conf", 2)), float(limits.get("max_depth", 4.5))
    variants, alignment = {BASELINE: lidar}, {}
    try:
        variants["promptda"] = load_segment(capture, segment, {"depth": {"source": PROMPTDA}})
        variants["promptda+lidarconf"] = load_segment(
            capture, segment, {"depth": {"source": PROMPTDA, "lidar_confidence_with_model_depth": True}})
    except FileNotFoundError as exc:
        print(f"[{segment}] PromptDA variants skipped: {exc}")
    for folder, (raw_name, aligned) in VDA_MODELS.items():
        try:
            raw = load_segment(capture, segment, {"depth": {"source": folder}})
        except FileNotFoundError as exc:
            print(f"[{segment}] {raw_name} and its aligned variants skipped: {exc}")
            continue
        variants[raw_name] = raw
        for name, mode in aligned.items():
            depth, info = depth_sources.align_to_lidar(raw.depth, raw.K_depth, lidar.depth, lidar.K_depth,
                                                       lidar.conf, mode, min_conf, max_depth)
            variants[name] = dataclasses.replace(raw, depth=depth, depth_source=name)
            alignment[name] = info
    return lidar, variants, alignment


def run_segment(capture: str, segment: str) -> tuple[list[dict], list[dict]]:
    lidar, variants, alignment = load_variants(capture, segment)
    refs = load_references(capture, segment, lidar)
    limits = lidar.capture_cfg.get("depth", {})
    pose_rows, accuracy_rows = [], []
    for name, data in variants.items():
        result = run_on_data(data)
        row = dict(segment=segment, variant=name, uses_lidar=USES_LIDAR[name],
                   **oc.pose_columns(result, refs), **oc.chain_columns(result),
                   kept_pct=100.0 * result.kept["combined"])
        if name in alignment:
            scale = alignment[name]["scale"]
            row.update(scale_median=float(np.median(scale)), scale_min=float(scale.min()),
                       scale_max=float(scale.max()),
                       shift_median_cm=100.0 * float(np.median(alignment[name]["shift"])))
        pose_rows.append(row)
        if name not in (BASELINE, "promptda+lidarconf"):
            accuracy = depth_sources.accuracy_vs_lidar(
                data.depth, data.K_depth, lidar.depth, lidar.K_depth, lidar.conf,
                int(limits.get("min_conf", 2)), float(limits.get("max_depth", 4.5)))
            accuracy_rows.append(dict(segment=segment, variant=name, **accuracy))
        print(f"[{segment}] {name}: ATE pgt {oc.fmt(row['ate_pgt_cm'])} cm, "
              f"ATE ARKit SE3 {oc.fmt(row['ate_arkit_se3_cm'])} cm, failed pairs {row['failed_pairs']}")
    return pose_rows, accuracy_rows


def write_markdown(capture: str, rows: list[dict], accuracy: list[dict], path: Path) -> None:
    pose = oc.md_table(rows, [
        ("segment", "segment", 0), ("variant", "variant", 0), ("ate_pgt_cm", "ATE pgt Sim3 cm", 2),
        ("rpe_step_cm", "RPE step cm", 2), ("rpe_step_deg", "RPE step deg", 3),
        ("rpe_1s_cm", "RPE 1 s cm", 2), ("rpe_1s_deg", "RPE 1 s deg", 3),
        ("ate_arkit_se3_cm", "ATE ARKit SE3 cm", 2), ("ate_arkit_sim3_cm", "ATE ARKit Sim3 cm", 2),
        ("scale_arkit", "scale vs ARKit", 3), ("failed_pairs", "failed pairs", 0),
        ("median_inliers", "median inliers", 0), ("median_points_per_frame", "points / frame", 0)])
    wins = oc.wins_table(rows, BASELINE, [
        ("ate_pgt_cm", "ATE pgt"), ("rpe_step_cm", "RPE step cm"), ("rpe_step_deg", "RPE step deg"),
        ("ate_arkit_se3_cm", "ATE ARKit SE3"), ("ate_arkit_sim3_cm", "ATE ARKit Sim3")])
    acc = oc.md_table(accuracy, [
        ("segment", "segment", 0), ("variant", "source", 0), ("abs_rel", "abs rel", 4),
        ("delta_105", "delta < 1.05", 3), ("delta_125", "delta < 1.25", 3), ("bias_cm", "bias cm", 2),
        ("ratio", "median source / LiDAR", 3), ("ratio_frame_min", "per-frame ratio min", 3),
        ("ratio_frame_max", "per-frame ratio max", 3), ("rmse_cm", "RMSE cm", 2)])
    scales = oc.md_table([r for r in rows if "scale_median" in r], [
        ("segment", "segment", 0), ("variant", "variant", 0), ("scale_median", "scale median", 3),
        ("scale_min", "scale min", 3), ("scale_max", "scale max", 3),
        ("shift_median_cm", "shift median cm", 1)])
    present = {row["variant"] for row in rows}
    uses = "\n".join(f"| {name} | {text} |" for name, text in USES_LIDAR.items() if name in present)
    path.write_text(f"""# {capture}: depth sources (PromptDA refinement, Video Depth Anything baseline)

Written by `scripts/exp_depth.py`. Only the depth changes; tracks, point filters, solver and
chaining are the default setting.

{oc.REFERENCE_NOTE}

| variant | uses the LiDAR? |
|---|---|
{uses}

`vda_*` is the Base (ViT-B) metric Video Depth Anything model, `vda_large_*` the Large
(ViT-L) one, both in streaming mode; a variant is listed only if its depth is in the cache.

**Which metric is fair for which source.** A depth source whose scale is wrong by a constant
factor gives a trajectory of the right shape and the wrong size. Sim3 alignment fits one
scale for the whole trajectory before measuring, so the Sim3 columns (ATE pgt, ATE ARKit
Sim3) judge the shape and are the fair ones for an unscaled monocular source (`vda_raw`,
`vda_large_raw`). The SE3 column keeps the size, so it also charges a source for a wrong
scale. Sim3 does not forgive a scale that changes from frame to frame. For the raw VDA
variants the fixed thresholds of the default setting (depth range below the capture's
limit, 3 cm RANSAC threshold) are applied to their own, wrongly scaled metres.

**Units.** Every Sim3 error is measured after scaling the run's trajectory onto the
reference, in that reference's frame, and converted to centimetres with one factor per
reference that does not depend on the run (1 for ARKit; for Pi3X the Sim3 scale that maps
Pi3X onto ARKit). So a wrongly sized trajectory such as `vda_raw`'s is compared in the same
centimetres as the others.

**Reading `scale vs ARKit`.** {oc.SCALE_NOTE}

**PromptDA: which comparison is fair.** `promptda+lidarconf` selects points with the same
rule as `lidar`, so it isolates the effect of the refined depth *values*. `promptda` (no
confidence filter, because the model gives no confidence) is how PromptDA would be used on
its own, and changes two things at once: the depth values and which points are used.

## Pose accuracy

{pose}

## Wins / losses against `lidar` (lower is a win)

{wins}

## Depth of each source against the LiDAR

Measured at LiDAR pixels with full confidence inside the depth range, pooled over all frames.
**The LiDAR is itself not ground truth**, so these numbers are disagreement with the LiDAR,
not error. PromptDA is prompted with this LiDAR depth, and the aligned VDA variants were
fitted to these same pixels, so their agreement is partly by construction. "bias" is the
median of source minus LiDAR; "per-frame ratio" is the range of the per-frame median ratio.

{acc}

## Scale fitted to the LiDAR (aligned VDA variants)

The factor the model depth was multiplied by; 1 / factor is how many times too far the
model reads.

{scales}
""")


def main(argv: list[str] | None = None) -> int:
    args = oc.parser(__doc__).parse_args(argv)
    cfg = io.load_capture_config(args.capture)
    rows, accuracy = [], []
    for segment in oc.segments_of(cfg, args.segments):
        try:
            seg_rows, seg_accuracy = run_segment(cfg["name"], segment)
        except FileNotFoundError as exc:
            print(f"[{segment}] skipped: {exc}")
            continue
        rows += seg_rows
        accuracy += seg_accuracy
    if not rows:
        print("nothing to report")
        return 1
    if not accuracy:
        print("no model depth found for any segment: only the LiDAR rows are reported")
    folder = oc.out_dir(cfg["name"])
    oc.write_csv(rows, folder / "depth.csv")
    oc.write_csv(accuracy, folder / "depth_accuracy.csv")
    write_markdown(cfg["name"], rows, accuracy, folder / "depth.md")
    oc.bar_figure(rows, [("ate_pgt_cm", "ATE vs Pi3X pseudo-GT, Sim3 (cm)"),
                         ("rpe_step_cm", "RPE step vs Pi3X (cm)"),
                         ("ate_arkit_se3_cm", "ATE vs ARKit, SE3 (cm)")],
                  folder / "depth.png",
                  f"{cfg['name']}: depth sources (log scale; references are not ground truth)", log=True)
    print(f"wrote {folder / 'depth.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
