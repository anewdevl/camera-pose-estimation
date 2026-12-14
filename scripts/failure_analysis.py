#!/usr/bin/env python
"""Failure analysis: are pose errors caused by the point tracks, the depth maps, or both?

    python scripts/failure_analysis.py cap01_14pro [more captures ...]

Uses only the capture itself (no public data, no ground truth). For every segment:

1. **Track quality, without depth**: tracks per frame, track lengths, and the epipolar
   (Sampson) error of the 2D tracks under a reference camera motion (ARKit, and the
   headline pseudo-GT on its sampled frames), split by track age.
2. **Depth quality, without tracks**: LiDAR confidence, the share of track observations
   that have usable depth, cross-view consistency of the depth maps under the ARKit
   motion, and LiDAR against PromptDA at the same pixels when PromptDA depth is cached.
3. **Swap tests**: the unchanged default pipeline rerun with (i) PromptDA depth instead
   of LiDAR, (ii) reference-projected tracks instead of the tracker's (anchored once at
   the query frame, and re-anchored at every solved pair), (iii) both. Plus a
   depth-only test of the metric translation scale against ARKit.
4. **Per-pair attribution**: the error of every solved frame pair against ARKit's
   relative pose, related to that pair's track and depth measures (rank correlation),
   and the worst one-second stretches.
5. **Verdict** per segment from rules written at the top of the report.

Outputs in ``results/<capture>/failure_analysis/``: ``failure_analysis.md``, the csv
files ``segments.csv``, ``swap_tests.csv``, ``epipolar_by_age.csv``, ``epipolar_by_gap.csv``,
``depth_scale_test.csv``, ``sample_pairs.csv``, ``frames.csv``, ``pairs.csv``,
``correlations.csv``, ``windows.csv``, and the figures
``swap_tests.png``, ``tracks_<segment>.png``, ``depth_<segment>.png``,
``attribution_<segment>.png``, ``timeline_<segment>.png``.

**References are not ground truth.** ARKit is the phone's own visual-inertial odometry
and the pseudo-GT is a model's prediction. An error in the reference pose, rolling
shutter or a time offset shows up in the epipolar and depth-warp errors as if tracks or
depth were at fault; the report says where that limits a conclusion.
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import diagnose as dg  # noqa: E402
from dtp import io, metrics  # noqa: E402
from dtp.pipeline import (SegmentData, load_references, load_segment,  # noqa: E402
                          set_metric_scales,
                          run_on_data)

PROMPTDA = "depth_promptda"
SAMPLE_GAP = 10          # frames between the pairs used for the segment-level measures
DEPTH_FRAME_STEP = 5     # LiDAR-vs-PromptDA agreement is computed on every 5th frame
WINDOW_S = 1.0           # length of the "stretches" in the worst-stretch table
GAPS = (5, 10, 30, 60, 120)   # frame gaps of the "epipolar error against gap" table
GAP_STRIDE = 15          # a pair of every gap starts at every 15th frame
SWAP_NAMES = {"default": "LiDAR depth + tracker tracks (default)",
              "depth_swap": "PromptDA depth + tracker tracks",
              "track_swap": "LiDAR depth + reference-projected tracks (anchored at the query frame)",
              "both_swap": "PromptDA depth + reference-projected tracks (anchored at the query frame)",
              "track_swap_pair": "LiDAR depth + reference-projected second pixel of each pair",
              "both_swap_pair": "PromptDA depth + reference-projected second pixel of each pair"}
COLORS = {"default": "#000000", "depth_swap": "#0072B2", "track_swap": "#D55E00",
          "both_swap": "#009E73", "track_swap_pair": "#E69F00", "both_swap_pair": "#56B4E9",
          "arkit": "#E69F00", "pgt": "#0072B2", "promptda": "#CC79A7"}

SCALE_GAP = 30           # frame gap of the pairs of the depth-only translation-scale test
SCALE_STRIDE = 15        # one such pair starts at every 15th frame
SCALES = np.round(np.arange(0.84, 1.1601, 0.02), 2)

# Verdict rules. They were written after the first complete run of this script on
# cap01_14pro (the only capture available then), so they are a reading aid for these
# clips, not a pre-registered test. See notes/evaluation_failure_analysis.md.
SWAP_GAIN = 0.25         # a swap "helps" when it removes at least this share of the error


# ------------------------------------------------------------------ small helpers
def _median(values) -> float | None:
    values = np.asarray([v for v in values if v is not None], np.float64)
    values = values[np.isfinite(values)]
    return float(np.median(values)) if len(values) else None


def _fmt(value, digits: int = 2) -> str:
    return "-" if value is None or not np.isfinite(value) else f"{value:.{digits}f}"


def _write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def sample_frames(frame_idx: np.ndarray, reference: io.Reference | None) -> np.ndarray:
    """Segment-local frames whose neighbours form the sample pairs (about ``SAMPLE_GAP`` apart).

    The frames of the headline pseudo-GT when there is one (so its relative poses can be
    used on exactly these pairs), otherwise every ``SAMPLE_GAP``-th frame.
    """
    if reference is not None and reference.kind == "pseudo_gt":
        local, _ = metrics.match_frames(frame_idx, reference.frame_idx)
        if len(local) >= 2:
            return local
    return np.arange(0, len(frame_idx), SAMPLE_GAP)


# ------------------------------------------------------------------ 1. tracks
def track_measures(data: SegmentData, usable: np.ndarray, pairs: list[tuple[int, int]],
                   poses: dict[str, np.ndarray]) -> tuple[list[dict], list[dict], dict]:
    """Epipolar error of the tracks on the sample pairs under each reference motion.

    ``poses`` maps a reference name to (N,4,4) poses with NaN where the reference has no
    pose for that frame. Returns per-pair rows, per-age-bin rows (errors of all pairs
    pooled) and ``{reference: pooled summary}``.
    """
    tracks = data.tracks
    pair_rows, age_rows, pooled = [], [], {}
    for name, T_wc in poses.items():
        errors, ages = [], []
        for a, b in pairs:
            if not (np.isfinite(T_wc[a]).all() and np.isfinite(T_wc[b]).all()):
                continue
            err, points = dg.epipolar_errors(tracks, T_wc, data.K_rgb, a, b)
            summary = dg.summarise_px(err)
            pair_rows.append(dict(reference=name, a=a, b=b, sampson_n=summary["n"],
                                  sampson_median_px=summary["median"], sampson_p90_px=summary["p90"],
                                  sampson_gross_frac=summary["gross_frac"]))
            errors.append(err)
            ages.append(b - tracks.query_frame[points])
        if not errors:
            continue
        errors, ages = np.concatenate(errors), np.concatenate(ages)
        pooled[name] = dg.summarise_px(errors)
        for label, summary in dg.split_by_age(errors, ages).items():
            age_rows.append(dict(reference=name, age_frames=label, **summary))
    return pair_rows, age_rows, pooled


def gap_measures(data: SegmentData, usable: np.ndarray) -> list[dict]:
    """Epipolar error under the ARKit motion as a function of the frame gap of the pair.

    A track that still follows the same physical point keeps a small error however far
    apart the two frames are; a track that has slid onto something else does not. Two
    point sets are reported: all points visible in both frames, and those that also pass
    the point filters in both (what the solver would be given for such a pair).
    """
    n = data.tracks.n_frames
    rows = []
    for gap in GAPS:
        pooled = {"visible": [], "usable": []}
        for a in range(0, n - gap, GAP_STRIDE):
            pooled["visible"].append(dg.epipolar_errors(data.tracks, data.T_wc_arkit, data.K_rgb, a, a + gap)[0])
            pooled["usable"].append(dg.epipolar_errors(data.tracks, data.T_wc_arkit, data.K_rgb, a, a + gap,
                                                       mask=usable)[0])
        for points, errors in pooled.items():
            if errors:
                rows.append(dict(gap_frames=gap, points=points, pairs=len(errors),
                                 **dg.summarise_px(np.concatenate(errors))))
    return rows


# ------------------------------------------------------------------ 2. depth
def depth_pair_measures(data: SegmentData, pairs: list[tuple[int, int]],
                        promptda: tuple[np.ndarray, np.ndarray] | None) -> list[dict]:
    """Cross-view depth consistency on the sample pairs under the ARKit motion (no tracks)."""
    rows = []
    for a, b in pairs:
        T_ab = dg.relative_pose(data.T_wc_arkit, a, b)
        row = dict(a=a, b=b)
        sources = {"lidar": (data.depth, data.K_depth, None)}
        if data.conf is not None:
            sources["lidar_conf2"] = (data.depth, data.K_depth, data.conf[a] >= 2)
        if promptda is not None:
            sources["promptda"] = (promptda[0], promptda[1], None)
        for name, (depth, K, mask) in sources.items():
            w = dg.warp_depth_error(depth[a], K[a], depth[b], K[b], T_ab, mask_a=mask)
            row.update({f"warp_{name}_abs_median_cm": None if w["abs_median"] is None else 100 * w["abs_median"],
                        f"warp_{name}_rel_median_pct": None if w["rel_median"] is None else 100 * w["rel_median"],
                        f"warp_{name}_signed_median_cm": None if w["signed_median"] is None else 100 * w["signed_median"],
                        f"warp_{name}_outlier_frac": w["outlier_frac"]})
        rows.append(row)
    return rows


def frame_measures(data: SegmentData, result, promptda) -> list[dict]:
    """Per-frame track counts and depth statistics."""
    tracks = data.tracks
    survival = dg.track_survival(tracks, result.valid)
    conf = None if data.conf is None else dg.confidence_fractions(data.conf)
    visible = tracks.vis & result.lifted.tracked
    rows = []
    for i in range(tracks.n_frames):
        n_vis = int(visible[i].sum())
        row = dict(frame=i, global_frame=int(data.frame_idx[i]), started=int(survival["started"][i]),
                   visible=int(survival["visible"][i]), usable=int(survival["usable"][i]),
                   visible_with_depth_frac=float((visible[i] & result.lifted.has_depth[i]).sum() / max(n_vis, 1)),
                   visible_confident_frac=float((visible[i] & result.lifted.has_depth[i]
                                                 & (result.lifted.depth_conf[i] >= 2)).sum() / max(n_vis, 1)),
                   visible_usable_frac=float((visible[i] & result.valid[i]).sum() / max(n_vis, 1)),
                   lidar_valid_frac=float((data.depth[i] > 0).mean()))
        if conf is not None:
            row.update(conf0_frac=float(conf[i, 0]), conf1_frac=float(conf[i, 1]), conf2_frac=float(conf[i, 2]))
        if promptda is not None and i % DEPTH_FRAME_STEP == 0:
            for label, mask in (("all", None), ("conf2", None if data.conf is None else data.conf[i] >= 2)):
                if label == "conf2" and mask is None:
                    continue
                agree = dg.depth_agreement(data.depth[i], data.K_depth[i], promptda[0][i], promptda[1][i], mask)
                row[f"promptda_vs_lidar_{label}_rel_median_pct"] = \
                    None if agree["rel_median"] is None else 100 * agree["rel_median"]
                row[f"promptda_vs_lidar_{label}_signed_median_cm"] = \
                    None if agree["signed_median"] is None else 100 * agree["signed_median"]
        rows.append(row)
    return rows


def scale_measures(data: SegmentData, promptda) -> list[dict]:
    """Depth-only translation-scale test under the ARKit motion (no tracks), per sample pair."""
    sources = {"lidar": (data.depth, data.K_depth, data.conf)}
    if promptda is not None:
        sources["promptda"] = (promptda[0], promptda[1], None)
    rows = []
    for a in range(0, len(data.frame_idx) - SCALE_GAP, SCALE_STRIDE):
        b = a + SCALE_GAP
        T_ab = dg.relative_pose(data.T_wc_arkit, a, b)
        row = dict(a=a, b=b, arkit_trans_cm=100 * float(np.linalg.norm(T_ab[:3, 3])))
        for name, (depth, K, conf) in sources.items():
            mask = None if conf is None else conf[a] >= 2
            row[f"best_scale_{name}"], _ = dg.translation_scale_from_depth(depth[a], K[a], depth[b], K[b],
                                                                         T_ab, SCALES, mask)
        rows.append(row)
    return rows


# ------------------------------------------------------------------ 3. swap tests
def score(T_wc: np.ndarray, frame_idx: np.ndarray, references: dict[str, io.Reference],
          pseudo: str | None, fps: float) -> dict:
    """ATE / RPE of one trajectory against the headline pseudo-GT (Sim3) and ARKit (SE3, Sim3).

    Errors against a non-metric pseudo-GT are in centimetres through the reference's
    ``metric_scale`` (reference -> ARKit Sim3 scale), the convention of
    ``metrics.evaluate_trajectory``; the factor does not depend on the trajectory scored.
    """
    out = {}
    set_metric_scales(references)
    if pseudo is not None:
        ref = references[pseudo]
        m = metrics.evaluate_trajectory(T_wc, frame_idx, ref.T_wc, ref.frame_idx, "sim3", fps,
                                        ref.metric_scale, ref.translation_units)
        out.update(pgt_ate_cm=m["ate_rmse_cm"], pgt_rpe_step_cm=m["rpe_step"]["trans_rmse_cm"],
                   pgt_rpe_step_deg=m["rpe_step"]["rot_rmse_deg"], pgt_rpe_1s_cm=m["rpe_1s"]["trans_rmse_cm"],
                   pgt_rpe_1s_deg=m["rpe_1s"]["rot_rmse_deg"])
    arkit = references["arkit"]
    for mode in ("se3", "sim3"):
        m = metrics.evaluate_trajectory(T_wc, frame_idx, arkit.T_wc, arkit.frame_idx, mode, fps)
        out[f"arkit_{mode}_ate_cm"] = m["ate_rmse_cm"]
        if mode == "se3":
            out.update(arkit_rpe_step_cm=m["rpe_step"]["trans_rmse_cm"],
                       arkit_rpe_step_deg=m["rpe_step"]["rot_rmse_deg"],
                       arkit_rpe_1s_cm=m["rpe_1s"]["trans_rmse_cm"], arkit_rpe_1s_deg=m["rpe_1s"]["rot_rmse_deg"])
        else:
            out["arkit_sim3_scale"] = m["scale"]
    i, j = metrics.match_frames(frame_idx, arkit.frame_idx)
    out["arkit_trans_ratio"], out["arkit_rot_ratio"] = dg.motion_ratio(
        T_wc[i], arkit.T_wc[j], max(2, int(round(WINDOW_S * fps))))
    return out


def swap_tests(data: SegmentData, result, references: dict[str, io.Reference], pseudo: str | None,
               fps: float) -> tuple[list[dict], dict]:
    """Rerun the default pipeline with one input replaced at a time.

    The depth swap keeps the LiDAR confidence filter (``lidar_confidence_with_model_depth``)
    so that the point filters stay the same and only the depth values change. The track
    swap anchors every point at the first frame where it passes the default filters with
    LiDAR depth and re-projects it with the ARKit poses into all frames; the pair-level
    track swap (``dg.pair_swap_chain``) keeps the default run's points and replaces only
    their pixel in the second frame of each pair. Returns the table rows and the
    ``anchored`` / ``anchored_at_query`` / ``observations_kept`` shares of the first.
    """
    name, segment = data.capture, data.segment
    swapped, anchor = dg.reference_projected_tracks(data.tracks, result.lifted.X, result.valid,
                                                    data.T_wc_arkit, data.K_rgb)
    seen = result.valid.any(axis=0) | (anchor >= 0)
    anchors = dict(anchored=float((anchor >= 0).mean()),
                   anchored_at_query=float((anchor[anchor >= 0] == data.tracks.query_frame[anchor >= 0]).mean())
                   if (anchor >= 0).any() else 0.0, points_ever_usable=int(seen.sum()))
    def pair_swap(base_data: SegmentData, base) -> tuple[np.ndarray, dict]:
        return dg.pair_swap_chain(base_data.tracks, base.lifted.X, base.valid, base_data.depth,
                                  base_data.K_depth, base_data.K_rgb, base_data.conf, base_data.K_conf,
                                  base_data.T_wc_arkit, base.config, base_data.timestamps)

    track_run = run_on_data(dataclasses.replace(data, tracks=swapped))
    anchors["observations_kept"] = float(track_run.valid.sum() / max(int(result.valid.sum()), 1))
    runs = {"default": (result.T_wc, result.info), "track_swap": (track_run.T_wc, track_run.info),
            "track_swap_pair": pair_swap(data, result)}
    depth_cfg = {"depth": {"source": PROMPTDA, "lidar_confidence_with_model_depth": True}}
    if (io.cache_dir(name, segment) / PROMPTDA).exists():
        other = load_segment(name, segment, depth_cfg)
        depth_run = run_on_data(other, depth_cfg)
        both_run = run_on_data(dataclasses.replace(other, tracks=swapped), depth_cfg)
        runs.update(depth_swap=(depth_run.T_wc, depth_run.info), both_swap=(both_run.T_wc, both_run.info),
                    both_swap_pair=pair_swap(other, depth_run))
    else:
        print(f"[{name}/{segment}] no {PROMPTDA} in the cache: depth swap skipped")
    rows = []
    for key in SWAP_NAMES:
        if key not in runs:
            continue
        T_wc, info = runs[key]
        rows.append(dict(variant=key, description=SWAP_NAMES[key],
                         **score(T_wc, data.frame_idx, references, pseudo, fps),
                         failed_pairs=info["n_failed_pairs"], median_inliers=info["median_inliers"],
                         median_shared_points=float(np.median([p["n_points"] for p in info["pairs"]]))))
    return rows, anchors


# ------------------------------------------------------------------ 4. per-pair attribution
def pair_measures(data: SegmentData, result) -> list[dict]:
    """One row per solved pair of the default run: its error against ARKit and its measures."""
    tracks, X, valid = data.tracks, result.lifted.X, result.valid
    dt = float(np.median(np.diff(data.timestamps)))
    rows = []
    for record in result.info["pairs"]:
        a, b = record["a"], record["b"]
        T_ref = dg.relative_pose(data.T_wc_arkit, a, b)
        T_est = dg.relative_pose(result.T_wc, a, b)
        err_t, err_r = dg.pose_error(T_est, T_ref)
        ref_t, ref_r = dg.motion_magnitude(T_ref)
        err, _ = dg.epipolar_errors(tracks, data.T_wc_arkit, data.K_rgb, a, b)
        sampson = dg.summarise_px(err)
        used, _ = dg.epipolar_errors(tracks, data.T_wc_arkit, data.K_rgb, a, b, mask=valid)
        shared = valid[a] & valid[b]
        visible_both = tracks.vis[a] & tracks.vis[b] & result.lifted.tracked[a] & result.lifted.tracked[b]
        warp = dg.warp_depth_error(data.depth[a], data.K_depth[a], data.depth[b], data.K_depth[b], T_ref)
        row = dict(a=a, b=b, gap=b - a, failed=int(record["failed"]),
                   err_trans_cm=100 * err_t, err_rot_deg=err_r,
                   ref_trans_cm_per_s=100 * ref_t / ((b - a) * dt), ref_rot_deg_per_s=ref_r / ((b - a) * dt),
                   est_over_ref_trans=float(np.linalg.norm(T_est[:3, 3]) / ref_t) if ref_t > 0 else None,
                   n_shared=record["n_points"], inlier_ratio=record["inlier_ratio"],
                   solver_residual_median_mm=None if record["residual_median"] is None
                   else 1000 * record["residual_median"],
                   sampson_median_px=sampson["median"], sampson_p90_px=sampson["p90"],
                   sampson_gross_frac=sampson["gross_frac"],
                   sampson_used_median_px=dg.summarise_px(used)["median"],
                   track_age_median=float(np.median(b - tracks.query_frame[shared])) if shared.any() else None,
                   usable_of_visible_frac=float(shared.sum() / max(int(visible_both.sum()), 1)),
                   warp_rel_median_pct=None if warp["rel_median"] is None else 100 * warp["rel_median"],
                   warp_abs_median_mm=None if warp["abs_median"] is None else 1000 * warp["abs_median"],
                   warp_outlier_frac=warp["outlier_frac"],
                   conf2_frac=None if data.conf is None else float((data.conf[b] >= 2).mean()),
                   depth_median_m=float(np.median(X[b, shared, 2])) if shared.any() else None)
        if shared.sum() >= 3:
            along, lateral = dg.residual_split(X[a, shared], X[b, shared], T_ref)
            row.update(residual_along_ray_median_mm=1000 * float(np.median(np.abs(along))),
                       residual_lateral_median_mm=1000 * float(np.median(lateral)))
        rows.append(row)
    return rows


ATTRIBUTION = (("track", "sampson_median_px"), ("track", "sampson_p90_px"), ("track", "sampson_gross_frac"),
               ("track", "sampson_used_median_px"), ("track", "n_shared"), ("track", "track_age_median"),
               ("depth", "warp_rel_median_pct"), ("depth", "warp_outlier_frac"), ("depth", "conf2_frac"),
               ("depth", "usable_of_visible_frac"), ("depth", "depth_median_m"),
               ("both", "inlier_ratio"), ("both", "solver_residual_median_mm"),
               ("both", "residual_along_ray_median_mm"), ("both", "residual_lateral_median_mm"),
               ("motion", "ref_rot_deg_per_s"), ("motion", "ref_trans_cm_per_s"))


def correlations(pair_rows: list[dict], kf_step: int) -> list[dict]:
    """Spearman rank correlation of the per-pair error with every per-pair measure.

    Computed over all pairs and over the keyframe-to-keyframe pairs only (same frame gap,
    and the only pairs whose error is carried forward along the trajectory).
    """
    def column(rows, key):
        return np.array([np.nan if r.get(key) is None else r[key] for r in rows], np.float64)

    out = []
    subsets = {"all pairs": pair_rows, "keyframe pairs": [r for r in pair_rows if r["gap"] == kf_step]}
    for subset, rows in subsets.items():
        for kind, key in ATTRIBUTION:
            out.append(dict(pairs=subset, n=len(rows), input=kind, measure=key,
                            rho_err_trans=dg.spearman(column(rows, key), column(rows, "err_trans_cm")),
                            rho_err_rot=dg.spearman(column(rows, key), column(rows, "err_rot_deg"))))
    return out


def window_measures(data: SegmentData, result, pair_rows: list[dict], fps: float) -> list[dict]:
    """Non-overlapping one-second stretches: error across the stretch and mean measures inside."""
    step = max(2, int(round(WINDOW_S * fps)))
    n = len(data.frame_idx)
    rows = []
    for start in range(0, n - 1, step):
        end = min(start + step, n - 1)
        if end - start < step // 2:
            continue
        T_ref = dg.relative_pose(data.T_wc_arkit, start, end)
        T_est = dg.relative_pose(result.T_wc, start, end)
        err_t, err_r = dg.pose_error(T_est, T_ref)
        ref_t, ref_r = dg.motion_magnitude(T_ref)
        inside = [r for r in pair_rows if start < r["b"] <= end]
        row = dict(start=start, end=end, err_trans_cm=100 * err_t, err_rot_deg=err_r,
                   ref_trans_cm=100 * ref_t, ref_rot_deg=ref_r,
                   est_over_ref_trans=float(np.linalg.norm(T_est[:3, 3]) / ref_t) if ref_t > 0 else None,
                   max_rot_deg_per_s=max(r["ref_rot_deg_per_s"] for r in inside))
        for key in ("sampson_median_px", "sampson_p90_px", "sampson_gross_frac", "n_shared", "inlier_ratio",
                    "warp_rel_median_pct", "conf2_frac", "usable_of_visible_frac",
                    "residual_along_ray_median_mm", "residual_lateral_median_mm"):
            row[key] = _median([r.get(key) for r in inside])
        rows.append(row)
    return rows


# ------------------------------------------------------------------ 5. verdict
def verdict(swaps: dict[str, dict], floor_cm: float | None) -> tuple[str, str]:
    """(verdict, reason) for one segment from the swap tests and the reference noise floor.

    Scored against the headline pseudo-GT when there is one (``pgt_ate_cm``). The track
    swap used is the pair-level one (same points as the default run). Rules:

    * not failing: the default error is not above the noise floor (the disagreement
      between the pseudo-GT and ARKit), so it cannot be told from reference error;
    * otherwise a swap "helps" when it removes at least ``SWAP_GAIN`` of the default
      error: tracks / depth when exactly one swap helps, both when both do or only the
      double swap does, undetermined when none does;
    * a gain smaller than the noise floor is reported as "undetermined (... suggested)":
      the reference cannot resolve a difference of that size.

    Without a pseudo-GT only ARKit is left, against which the track swap is circular, so
    the verdict is "undetermined (no independent reference)" unless the depth swap helps.
    """
    default = swaps["default"]
    if "pgt_ate_cm" not in default:
        base = default["arkit_se3_ate_cm"]
        depth = swaps.get("depth_swap")
        if depth and depth["arkit_se3_ate_cm"] < (1 - SWAP_GAIN) * base:
            return "depth (ARKit only)", (f"ATE vs ARKit SE3 {base:.2f} -> {depth['arkit_se3_ate_cm']:.2f} cm with "
                                          "PromptDA depth; no pseudo-GT, so the track swap cannot be scored fairly")
        return "undetermined (no independent reference)", \
            f"ATE vs ARKit SE3 {base:.2f} cm; no pseudo-GT to score the track swap against"
    base = default["pgt_ate_cm"]
    floor_text = "unknown" if floor_cm is None else f"{floor_cm:.2f} cm"
    if floor_cm is not None and base <= floor_cm:
        return "not failing", (f"ATE {base:.2f} cm vs the pseudo-GT is not above the reference "
                               f"noise floor ({floor_text})")
    keys = ("depth_swap", "track_swap_pair", "both_swap_pair")
    helps = {key: key in swaps and swaps[key]["pgt_ate_cm"] < (1 - SWAP_GAIN) * base for key in keys}
    detail = ", ".join(f"{key} {swaps[key]['pgt_ate_cm']:.2f}" for key in keys if key in swaps)
    reason = f"ATE vs pseudo-GT: default {base:.2f} cm; {detail}; noise floor {floor_text}"
    if helps["depth_swap"] and helps["track_swap_pair"]:
        label, used = "both", ("depth_swap", "track_swap_pair")
    elif helps["track_swap_pair"]:
        label, used = "tracks", ("track_swap_pair",)
    elif helps["depth_swap"]:
        label, used = "depth", ("depth_swap",)
    elif helps["both_swap_pair"]:
        label, used = "both", ("both_swap_pair",)
    else:
        return "undetermined", reason
    gain = base - min(swaps[key]["pgt_ate_cm"] for key in used)
    if floor_cm is not None and gain < floor_cm:
        return f"undetermined ({label} suggested)", reason + f"; the gain {gain:.2f} cm is below the floor"
    return label, reason


# ------------------------------------------------------------------ figures
def plot_swaps(path: Path, swap_rows: list[dict], floors: dict[str, float | None]) -> None:
    """ATE of the four input combinations per segment, against the pseudo-GT and ARKit."""
    segments = list(dict.fromkeys(r["segment"] for r in swap_rows))
    has_pgt = any("pgt_ate_cm" in r for r in swap_rows)
    panels = ([("pgt_ate_cm", "ATE vs headline pseudo-GT, Sim3 (cm)")] if has_pgt else []) + \
        [("arkit_se3_ate_cm", "ATE vs ARKit, SE3 (cm)\ncircular for the track swaps")]
    fig, axes = plt.subplots(1, len(panels), figsize=(7 * len(panels), 5.2), squeeze=False)
    width = 0.8 / len(SWAP_NAMES)
    for ax, (key, title) in zip(axes[0], panels):
        for k, variant in enumerate(SWAP_NAMES):
            values = [next((r.get(key) for r in swap_rows if r["segment"] == s and r["variant"] == variant), None)
                      for s in segments]
            x = np.arange(len(segments)) + (k - (len(SWAP_NAMES) - 1) / 2) * width
            ax.bar(x, [0 if v is None else v for v in values], width, color=COLORS[variant],
                   label=SWAP_NAMES[variant])
            for xi, v in zip(x, values):
                if v is not None:
                    ax.text(xi, v, f"{v:.1f}", ha="center", va="bottom", fontsize=6)
        if key == "pgt_ate_cm":
            for i, s in enumerate(segments):
                if floors.get(s) is not None:
                    ax.hlines(floors[s], i - 0.45, i + 0.45, color="#999999", ls="--", lw=1.2,
                              label="noise floor: pseudo-GT vs ARKit" if i == 0 else None)
        ax.set_xticks(np.arange(len(segments)), segments)
        ax.set_title(title, fontsize=9)
        ax.grid(alpha=0.3, axis="y")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, fontsize=7, ncol=2, loc="lower center")
    fig.suptitle("Swap tests: one input replaced at a time (references are not ground truth)", fontsize=10)
    fig.tight_layout(rect=(0, 0.16, 1, 1))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def _shade(ax, windows: list[dict]) -> None:
    for w in windows:
        ax.axvspan(w["start"], w["end"], color="#D55E00", alpha=0.12, lw=0)


def plot_tracks(path: Path, segment: str, frames: list[dict], sample_rows: list[dict],
                pair_rows: list[dict], pseudo: str | None) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    x = [r["frame"] for r in frames]
    for key, color in (("started", "#BBBBBB"), ("visible", "#0072B2"), ("usable", "#000000")):
        axes[0].plot(x, [r[key] for r in frames], color=color, label=f"{key} tracks", lw=1.3)
    axes[0].set_ylabel("tracks per frame")
    axes[0].legend(fontsize=8, ncol=3)
    for name, color in (("arkit", COLORS["arkit"]), (pseudo, COLORS["pgt"])):
        rows = [r for r in sample_rows if r.get("reference") == name]
        if not rows:
            continue
        mid = [0.5 * (r["a"] + r["b"]) for r in rows]
        axes[1].plot(mid, [r["sampson_median_px"] for r in rows], color=color, marker="o", ms=3, lw=1.3,
                     label=f"median, {name} motion")
        axes[1].plot(mid, [r["sampson_p90_px"] for r in rows], color=color, lw=0.9, ls=":",
                     label=f"90th pct, {name} motion")
    axes[1].set_yscale("log")
    axes[1].set_ylabel(f"epipolar error (px)\npairs ~{SAMPLE_GAP} frames apart")
    axes[1].legend(fontsize=7, ncol=2)
    axes[2].plot([r["b"] for r in pair_rows], [r["ref_rot_deg_per_s"] for r in pair_rows],
                 color=COLORS["arkit"], lw=1.0)
    axes[2].set_ylabel("ARKit rotation\nspeed (deg/s)")
    axes[2].set_xlabel("frame in segment")
    for ax in axes:
        ax.grid(alpha=0.3, which="both")
    axes[0].set_title(f"{segment}: track quality measured without depth (pixels at {SAMPLE_GAP}-frame gaps; "
                      "includes reference-pose and rolling-shutter error)", fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_depth(path: Path, segment: str, frames: list[dict], sample_rows: list[dict]) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    x = [r["frame"] for r in frames]
    if "conf2_frac" in frames[0]:
        axes[0].plot(x, [r["conf2_frac"] for r in frames], color="#000000", lw=1.3,
                     label="LiDAR pixels with confidence 2")
    axes[0].plot(x, [r["visible_usable_frac"] for r in frames], color="#0072B2", lw=1.3,
                 label="visible tracks that pass the depth filters")
    axes[0].plot(x, [r["visible_with_depth_frac"] for r in frames], color="#BBBBBB", lw=1.0,
                 label="visible tracks with any valid depth")
    axes[0].set_ylabel("fraction")
    axes[0].set_ylim(0, 1.05)
    axes[0].legend(fontsize=7, ncol=3)
    rows = [r for r in sample_rows if r.get("reference") == "arkit"]
    mid = [0.5 * (r["a"] + r["b"]) for r in rows]
    for name, color, label in (("lidar", "#000000", "LiDAR"), ("lidar_conf2", "#009E73", "LiDAR, confidence 2"),
                               ("promptda", COLORS["promptda"], "PromptDA")):
        key = f"warp_{name}_rel_median_pct"
        if rows and key in rows[0]:
            axes[1].plot(mid, [r[key] for r in rows], color=color, marker="o", ms=3, lw=1.3, label=label)
    axes[1].set_ylabel("cross-view depth\ndifference, median (%)")
    axes[1].legend(fontsize=7, ncol=3)
    key = "promptda_vs_lidar_conf2_rel_median_pct"
    sampled = [r for r in frames if r.get(key) is not None]
    if sampled:
        axes[2].plot([r["frame"] for r in sampled], [r[key] for r in sampled], color=COLORS["promptda"],
                     lw=1.3, label="confidence-2 pixels")
        other = "promptda_vs_lidar_all_rel_median_pct"
        axes[2].plot([r["frame"] for r in sampled], [r[other] for r in sampled], color="#BBBBBB", lw=1.0,
                     label="all valid pixels")
        axes[2].legend(fontsize=7)
    axes[2].set_ylabel("PromptDA vs LiDAR,\nmedian |diff| (%)")
    axes[2].set_xlabel("frame in segment")
    for ax in axes:
        ax.grid(alpha=0.3)
    axes[0].set_title(f"{segment}: depth quality measured without tracks (cross-view test uses ARKit motion "
                      f"over ~{SAMPLE_GAP} frames, so it includes ARKit's error)", fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_attribution(path: Path, segment: str, pair_rows: list[dict], corr_rows: list[dict]) -> None:
    """Scatter of the per-pair translation error against track, depth and motion measures."""
    panels = (("sampson_median_px", "tracks: epipolar error, median (px)"),
              ("sampson_gross_frac", "tracks: share of gross epipolar errors"),
              ("n_shared", "tracks: shared usable points"),
              ("warp_rel_median_pct", "depth: cross-view difference, median (%)"),
              ("residual_along_ray_median_mm", "3D residual along the ray (mm): depth-like"),
              ("residual_lateral_median_mm", "3D residual across the ray (mm): track-like"),
              ("ref_rot_deg_per_s", "motion: ARKit rotation speed (deg/s)"),
              ("ref_trans_cm_per_s", "motion: ARKit translation speed (cm/s)"))
    rho = {r["measure"]: r["rho_err_trans"] for r in corr_rows if r["pairs"] == "all pairs"}
    fig, axes = plt.subplots(2, 4, figsize=(15, 7.5), constrained_layout=True)
    gaps = np.array([r["gap"] for r in pair_rows])
    y = np.array([r["err_trans_cm"] for r in pair_rows])
    for ax, (key, label) in zip(axes.ravel(), panels):
        x = np.array([np.nan if r.get(key) is None else r[key] for r in pair_rows], np.float64)
        points = ax.scatter(x, y, c=gaps, s=7, cmap="viridis", alpha=0.7)
        ax.set_xlabel(label, fontsize=8)
        ax.set_title(f"Spearman rho = {_fmt(rho.get(key))}", fontsize=9)
        ax.set_yscale("log")
        ax.grid(alpha=0.3, which="both")
    for ax in axes[:, 0]:
        ax.set_ylabel("pair translation error vs ARKit (cm)")
    fig.colorbar(points, ax=axes, label="frame gap of the pair", shrink=0.8)
    fig.suptitle(f"{segment}: per-pair error of the default run against per-pair measures "
                 "(ARKit is the reference, not ground truth)", fontsize=10)
    fig.savefig(path, dpi=120)
    plt.close(fig)


def plot_timeline(path: Path, segment: str, pair_rows: list[dict], windows: list[dict],
                  worst: list[dict]) -> None:
    """Per-pair error and measures over time with the worst one-second stretches shaded."""
    panels = (("err_trans_cm", "pair translation\nerror vs ARKit (cm)", True),
              ("sampson_median_px", "tracks: epipolar\nerror median (px)", True),
              ("warp_rel_median_pct", "depth: cross-view\ndifference (%)", False),
              ("n_shared", "shared usable\npoints", False),
              ("ref_rot_deg_per_s", "ARKit rotation\nspeed (deg/s)", False))
    fig, axes = plt.subplots(len(panels) + 1, 1, figsize=(9, 10), sharex=True)
    x = [r["b"] for r in pair_rows]
    for ax, (key, label, log) in zip(axes, panels):
        ax.plot(x, [np.nan if r.get(key) is None else r[key] for r in pair_rows], color="#000000", lw=0.9)
        ax.set_ylabel(label, fontsize=8)
        if log:
            ax.set_yscale("log")
    axes[-1].step([w["end"] for w in windows], [w["err_trans_cm"] for w in windows], where="pre",
                  color="#000000", lw=1.3)
    axes[-1].set_ylabel("error across each\n1 s stretch (cm)", fontsize=8)
    axes[-1].set_xlabel("frame in segment")
    for ax in axes:
        ax.grid(alpha=0.3, which="both")
        _shade(ax, worst)
    axes[0].set_title(f"{segment}: default run over time; shaded = the worst one-second stretches", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


# ------------------------------------------------------------------ report
def _table(rows: list[dict], columns: list[tuple[str, str, int]]) -> list[str]:
    """Markdown table; ``columns`` = (key, header, digits; digits < 0 = text)."""
    out = ["| " + " | ".join(h for _, h, _ in columns) + " |",
           "|" + "|".join("---" if d < 0 else "---:" for _, _, d in columns) + "|"]
    for r in rows:
        cells = [str(r.get(k, "-")) if d < 0 else _fmt(r.get(k), d) for k, _, d in columns]
        out.append("| " + " | ".join(cells) + " |")
    return out


def write_report(path: Path, capture: str, segments: list[dict], swap_rows: list[dict],
                 age_rows: list[dict], gap_rows: list[dict], corr_rows: list[dict],
                 worst_rows: list[dict]) -> None:
    has_pgt = any(s.get("pseudo_gt") for s in segments)
    lines = [f"# {capture}: failure analysis", "",
             "Written by `scripts/failure_analysis.py`. Question: when the pose is poor, is the cause the",
             "point tracks, the depth maps, or both? Everything below is measured on the capture itself.",
             "**ARKit and the pseudo-GT are references, not ground truth**; an error in the reference",
             "pose, rolling shutter or a camera/pose time offset is counted by the epipolar and",
             "depth-warp measures as if tracks or depth were wrong.", "",
             "## Verdict per segment", "",
             "Rules (written after the first full run on cap01_14pro, so a reading aid, not a pre-registered",
             "test): a segment is *not failing* when its ATE against the headline pseudo-GT is not above the",
             "noise floor of that reference (the reference's own ATE against ARKit). Otherwise the cause is the",
             f"input whose swap removes at least {100 * SWAP_GAIN:.0f} % of the error (pair-level track swap, PromptDA",
             "depth swap); when that gain is smaller than the noise floor the verdict is \"undetermined\" with",
             "the suggested input in brackets. Without a pseudo-GT the track swap cannot be scored fairly.",
             "The labels compress the tables below; read them together with the scale section.", "",
             *_table(segments, [("segment", "segment", -1), ("verdict", "verdict", -1), ("reason", "evidence", -1)]),
             "", "## Swap tests", "",
             "The default pipeline rerun with one input replaced. *Depth swap*: PromptDA depth (LiDAR-",
             "prompted, so not independent of the LiDAR) with the same tracks and the same LiDAR confidence",
             "filter. *Track swap, anchored at the query frame*: every point is anchored at its LiDAR 3D",
             "position in the first frame where it passes the filters and re-projected into all other frames",
             "with the **ARKit** poses; the tracker's visibility is kept and depth is read at the new pixels.",
             "*Track swap, pair level*: the points and their first-frame pixels are those of the default run;",
             "only the pixel in the second frame of each solved pair is replaced by the ARKit re-projection.",
             "The pair-level swap keeps the point set (see \"median shared points\"); the query-anchored one",
             "loses the observations of long-lived tracks, which no longer agree with the geometry (see the",
             "gap table below), so it changes two things at once.", "",
             "**Circularity.** Reference-projected pixels are built from ARKit, so a track-swapped run is",
             "pulled towards ARKit by construction. Its ARKit columns are not an accuracy: they show how",
             "closely the pipeline reproduces the poses it was handed, i.e. the error the *depth alone*",
             "leaves, if ARKit is right. Its pseudo-GT column is independent of ARKit only in part: a run",
             "that reproduces ARKit scores about what ARKit scores (the noise floor). So the track swap can",
             "show an upper bound on what tracks that agree with ARKit would gain and how small the",
             "depth-only error is; it cannot show that the tracker rather than ARKit is wrong, and nothing",
             "finer than the noise floor. \"Translation / rotation ratio\" = how much motion the run reports",
             "relative to ARKit over one-second windows (1 = the same).", ""]
    columns = [("segment", "segment", -1), ("description", "inputs", -1)]
    if has_pgt:
        columns += [("pgt_ate_cm", "ATE vs pseudo-GT cm", 2), ("pgt_rpe_step_cm", "RPE step cm", 2),
                    ("pgt_rpe_step_deg", "RPE step deg", 3)]
    columns += [("arkit_se3_ate_cm", "ATE vs ARKit SE3 cm", 2), ("arkit_sim3_ate_cm", "ATE vs ARKit Sim3 cm", 2),
                ("arkit_trans_ratio", "translation ratio", 3), ("arkit_rot_ratio", "rotation ratio", 3),
                ("arkit_rpe_1s_cm", "RPE 1 s vs ARKit cm", 2), ("arkit_rpe_1s_deg", "deg", 3),
                ("median_shared_points", "median shared points", 0)]
    lines += _table(swap_rows, columns)
    if has_pgt:
        lines += ["", "Noise floor (headline pseudo-GT vs ARKit, Sim3 ATE): "
                  + ", ".join(f"{s['segment']} {_fmt(s.get('floor_cm'))} cm" for s in segments) + "."]
    lines += ["", "Query-anchored tracks: "
              + "; ".join(f"{s['segment']}: {100 * s['anchored']:.1f} % of points anchored, "
                          f"{100 * s['anchored_at_query']:.1f} % of those at their query frame, "
                          f"{100 * s['observations_kept']:.0f} % as many usable observations as the default run"
                          for s in segments)
              + ". Points that never pass the filters have no anchor and are unused in both runs.", "",
              "## Metric scale: our translation against ARKit's, and what the depth maps alone say", "",
              "\"Translation / rotation ratio\": motion of the default run relative to ARKit over one-second",
              "windows. A tracker that under-reports image motion would lower both; a ratio that is off for",
              "translation only is a disagreement about metric scale. \"Depth-only scale\": the factor on",
              f"ARKit's translation that makes depth maps {SCALE_GAP} frames apart most consistent with each other",
              "(median and interquartile range over pairs; no tracks involved; LiDAR at confidence 2). It has",
              "its own bias, so compare it between segments rather than with 1. It cannot say whether the",
              "depth or ARKit is right.", "",
              *_table(segments, [("segment", "segment", -1), ("trans_ratio", "translation ratio (default run)", 3),
                                 ("rot_ratio", "rotation ratio (default run)", 3),
                                 ("depth_scale_lidar", "depth-only scale, LiDAR (median)", 3),
                                 ("depth_scale_lidar_iqr", "IQR", -1),
                                 ("depth_scale_promptda", "depth-only scale, PromptDA (median)", 3),
                                 ("depth_scale_promptda_iqr", "IQR", -1),
                                 ("depth_scale_lidar_pairs", "pairs", 0)]), "",
              "## Track quality, measured without depth", "",
              f"Epipolar (Sampson) error of the tracker's 2D positions for frame pairs about {SAMPLE_GAP} frames",
              "apart, under the reference's relative pose, over points the tracker marks visible in both",
              f"frames. \"Gross\" = above {dg.GROSS_PX:g} px (2 px at the tracker's 512-px input; the RGB frame",
              "is 1920 px wide). It sees only the error across the epipolar line.", "",
              *_table(segments, [("segment", "segment", -1), ("visible_median", "visible tracks / frame (median)", 0),
                                 ("visible_min", "min", 0), ("usable_median", "usable 3D points / frame (median)", 0),
                                 ("usable_min", "min", 0), ("visible_length_median", "visible track length (median frames)", 0),
                                 ("sampson_arkit_median_px", "Sampson median px (ARKit)", 2),
                                 ("sampson_arkit_p90_px", "p90 px", 2), ("sampson_arkit_gross_frac", "gross frac", 3),
                                 ("sampson_pgt_median_px", "Sampson median px (pseudo-GT)", 2),
                                 ("sampson_pgt_p90_px", "p90 px", 2), ("sampson_pgt_gross_frac", "gross frac", 3)]),
              "", "By track age (frames since the point was queried), all sample pairs pooled:", "",
              *_table(age_rows, [("segment", "segment", -1), ("reference", "reference motion", -1),
                                 ("age_frames", "track age", -1), ("n", "observations", 0),
                                 ("median", "median px", 2), ("p90", "p90 px", 2), ("gross_frac", "gross frac", 3)]),
              "", "Against the frame gap of the pair (ARKit motion; a pair starts every "
              f"{GAP_STRIDE} frames). A track that still follows the same physical point keeps a small error",
              "at any gap; \"usable\" = points that also pass the point filters in both frames:", "",
              *_table(gap_rows, [("segment", "segment", -1), ("gap_frames", "gap (frames)", 0),
                                 ("points", "points", -1), ("pairs", "pairs", 0), ("n", "observations", 0),
                                 ("median", "median px", 2), ("p90", "p90 px", 2), ("gross_frac", "gross frac", 3)]),
              "", "## Depth quality, measured without tracks", "",
              f"Cross-view test: depth map a warped into frame b (~{SAMPLE_GAP} frames later) with the ARKit motion",
              "and compared with depth map b; medians over pixels, depth edges excluded; \"outliers\" = pixels",
              "differing by more than 5 % (occlusion or gross depth error). An ARKit translation error along",
              "the viewing direction adds directly to this number.", "",
              *_table(segments, [("segment", "segment", -1), ("conf2_median", "LiDAR pixels at confidence 2 (median)", 3),
                                 ("conf2_min", "min", 3), ("visible_usable_median", "visible tracks passing depth filters", 3),
                                 ("warp_lidar_rel_median_pct", "LiDAR cross-view median %", 2),
                                 ("warp_lidar_abs_median_cm", "cm", 2), ("warp_lidar_outlier_frac", "outliers", 3),
                                 ("warp_lidar_conf2_rel_median_pct", "LiDAR conf-2 cross-view %", 2),
                                 ("warp_promptda_rel_median_pct", "PromptDA cross-view %", 2),
                                 ("warp_promptda_abs_median_cm", "cm", 2),
                                 ("promptda_vs_lidar_conf2_rel_median_pct", "PromptDA vs LiDAR (conf 2) median %", 2),
                                 ("promptda_vs_lidar_conf2_signed_median_cm", "signed cm", 2)]),
              "", "## Per-pair attribution (default run)", "",
              "Every solved frame pair has an error against ARKit's relative pose and its own track, depth",
              "and motion measures. Spearman rank correlation with the pair's translation / rotation error;",
              "\"keyframe pairs\" are the keyframe-to-keyframe pairs (equal frame gap). Correlation is not",
              "cause: fast motion raises the error and several measures at once.", ""]
    for segment in (s["segment"] for s in segments):
        rows = [r for r in corr_rows if r["segment"] == segment]
        both = {}
        for r in rows:
            entry = both.setdefault(r["measure"], dict(input=r["input"], measure=r["measure"]))
            tag = "all" if r["pairs"] == "all pairs" else "kf"
            entry[f"t_{tag}"], entry[f"r_{tag}"], entry[f"n_{tag}"] = r["rho_err_trans"], r["rho_err_rot"], r["n"]
        first = next(iter(both.values()))
        lines += [f"### {segment} ({first['n_all']} pairs, {first['n_kf']} keyframe pairs)", "",
                  *_table(list(both.values()), [("input", "input", -1), ("measure", "measure", -1),
                                                ("t_all", "rho, trans err, all pairs", 2),
                                                ("r_all", "rho, rot err, all pairs", 2),
                                                ("t_kf", "rho, trans err, keyframe pairs", 2),
                                                ("r_kf", "rho, rot err, keyframe pairs", 2)]), ""]
    lines += ["## Worst one-second stretches", "",
              "The two stretches of each segment with the largest relative-pose error against ARKit across",
              "the stretch, with the median of the per-pair measures inside and, in brackets, that value",
              "divided by the segment's median over all stretches.", "",
              *_table(worst_rows, [("segment", "segment", -1), ("frames", "frames", -1),
                                   ("err_trans_cm", "error cm", 2), ("err_rot_deg", "error deg", 2),
                                   ("est_over_ref_trans", "our / ARKit translation", 3),
                                   ("ref_rot_deg", "rotation in stretch deg", 1),
                                   ("sampson_text", "Sampson median px", -1), ("gross_text", "gross frac", -1),
                                   ("warp_text", "depth cross-view %", -1), ("shared_text", "shared points", -1),
                                   ("along_text", "residual along ray mm", -1),
                                   ("lateral_text", "residual across ray mm", -1)]),
              "", "## Files", "",
              "`segments.csv`, `swap_tests.csv`, `epipolar_by_age.csv`, `epipolar_by_gap.csv`,",
              "`depth_scale_test.csv`, `sample_pairs.csv`, `frames.csv`, `pairs.csv`, `correlations.csv`,",
              "`windows.csv`; figures `swap_tests.png` and per segment",
              "`tracks_*.png`, `depth_*.png`, `attribution_*.png`, `timeline_*.png`."]
    path.write_text("\n".join(lines) + "\n")


# ------------------------------------------------------------------ main
def analyse_segment(name: str, segment: str, out: Path) -> dict | None:
    """All measurements for one segment; returns the tables' rows, or None if it has no tracks."""
    try:
        data = load_segment(name, segment)
    except FileNotFoundError as exc:
        print(f"[{name}/{segment}] skipped: {exc}")
        return None
    out.mkdir(parents=True, exist_ok=True)
    fps = 1.0 / float(np.median(np.diff(data.timestamps)))
    result = run_on_data(data)
    references = load_references(name, segment, data)
    pseudo = next((k for k, ref in references.items() if ref.kind == "pseudo_gt"), None)
    if pseudo is None:
        print(f"[{name}/{segment}] no pseudo-GT: ARKit is the only reference")
    promptda = None
    if (io.cache_dir(name, segment) / PROMPTDA).exists():
        promptda = io.load_model_depth(io.cache_dir(name, segment) / PROMPTDA, data.frame_idx)

    # reference poses on the segment's frames (NaN where a sampled reference has none)
    poses = {"arkit": data.T_wc_arkit}
    floor_cm = None
    if pseudo is not None:
        ref = references[pseudo]
        local, at = metrics.match_frames(data.frame_idx, ref.frame_idx)
        T = np.full((len(data.frame_idx), 4, 4), np.nan)
        T[local] = ref.T_wc[at]
        poses[pseudo] = T
        arkit = references["arkit"]
        floor = metrics.evaluate_trajectory(ref.T_wc, ref.frame_idx, arkit.T_wc, arkit.frame_idx, "sim3", fps)
        floor_cm = floor["ate_rmse_cm"]   # measured in ARKit's frame, i.e. in metres
    samples = sample_frames(data.frame_idx, references.get(pseudo) if pseudo else None)
    pairs = list(zip(samples[:-1].tolist(), samples[1:].tolist()))

    sample_rows, age_rows, pooled = track_measures(data, result.valid, pairs, poses)
    gap_rows = gap_measures(data, result.valid)
    scale_rows = scale_measures(data, promptda)
    depth_rows = {(r["a"], r["b"]): r for r in depth_pair_measures(data, pairs, promptda)}
    for row in sample_rows:
        if row["reference"] == "arkit":
            row.update(depth_rows[(row["a"], row["b"])])
    frames = frame_measures(data, result, promptda)
    swap_rows, anchors = swap_tests(data, result, references, pseudo, fps)
    pair_rows = pair_measures(data, result)
    corr_rows = correlations(pair_rows, result.config["chaining"]["kf_step"])
    windows = window_measures(data, result, pair_rows, fps)
    worst = sorted(windows, key=lambda w: -w["err_trans_cm"])[:2]

    survival = dg.track_survival(data.tracks, result.valid)
    arkit_rows = [r for r in sample_rows if r["reference"] == "arkit"]
    label, reason = verdict({r["variant"]: r for r in swap_rows}, floor_cm)
    summary = dict(segment=segment, verdict=label, reason=reason, pseudo_gt=pseudo, floor_cm=floor_cm,
                   **anchors,
                   visible_median=float(np.median(survival["visible"])), visible_min=int(survival["visible"].min()),
                   usable_median=float(np.median(survival["usable"])), usable_min=int(survival["usable"].min()),
                   visible_length_median=float(np.median(survival["visible_length"])),
                   usable_length_median=float(np.median(survival["usable_length"])),
                   visible_usable_median=_median([r["visible_usable_frac"] for r in frames]),
                   conf2_median=_median([r.get("conf2_frac") for r in frames]),
                   conf2_min=min((r["conf2_frac"] for r in frames if "conf2_frac" in r), default=None),
                   max_rot_deg_per_s=max(r["ref_rot_deg_per_s"] for r in pair_rows))
    default_row = next(r for r in swap_rows if r["variant"] == "default")
    summary.update(trans_ratio=default_row["arkit_trans_ratio"], rot_ratio=default_row["arkit_rot_ratio"])
    for source in ("lidar", "promptda"):
        best = np.array([r[f"best_scale_{source}"] for r in scale_rows
                         if r.get(f"best_scale_{source}") is not None], np.float64)
        if len(best):
            q25, q50, q75 = np.percentile(best, [25, 50, 75])
            summary.update({f"depth_scale_{source}": float(q50), f"depth_scale_{source}_iqr": f"{q25:.3f}-{q75:.3f}",
                            f"depth_scale_{source}_pairs": int(len(best))})
    for key, source in (("arkit", "arkit"), ("pgt", pseudo)):
        if source in pooled:
            summary.update({f"sampson_{key}_median_px": pooled[source]["median"],
                            f"sampson_{key}_p90_px": pooled[source]["p90"],
                            f"sampson_{key}_gross_frac": pooled[source]["gross_frac"]})
    for key in arkit_rows[0] if arkit_rows else ():
        if key.startswith("warp_"):
            summary[key] = _median([r.get(key) for r in arkit_rows])
    for key in ("promptda_vs_lidar_conf2_rel_median_pct", "promptda_vs_lidar_conf2_signed_median_cm",
                "promptda_vs_lidar_all_rel_median_pct"):
        summary[key] = _median([r.get(key) for r in frames])

    typical = {key: _median([w.get(key) for w in windows])
               for key in ("sampson_median_px", "sampson_gross_frac", "warp_rel_median_pct", "n_shared",
                           "residual_along_ray_median_mm", "residual_lateral_median_mm")}

    def with_ratio(w: dict, key: str, digits: int) -> str:
        value, base = w.get(key), typical[key]
        if value is None:
            return "-"
        return f"{value:.{digits}f}" + (f" ({value / base:.1f}x)" if base else "")

    worst_rows = [dict(w, segment=segment, frames=f"{w['start']}-{w['end']}",
                       sampson_text=with_ratio(w, "sampson_median_px", 2),
                       gross_text=with_ratio(w, "sampson_gross_frac", 3),
                       warp_text=with_ratio(w, "warp_rel_median_pct", 2),
                       shared_text=with_ratio(w, "n_shared", 0),
                       along_text=with_ratio(w, "residual_along_ray_median_mm", 1),
                       lateral_text=with_ratio(w, "residual_lateral_median_mm", 1)) for w in worst]

    plot_tracks(out / f"tracks_{segment}.png", segment, frames, sample_rows, pair_rows, pseudo)
    plot_depth(out / f"depth_{segment}.png", segment, frames, sample_rows)
    plot_attribution(out / f"attribution_{segment}.png", segment, pair_rows, corr_rows)
    plot_timeline(out / f"timeline_{segment}.png", segment, pair_rows, windows, worst)
    print(f"[{name}/{segment}] verdict: {label} ({reason})")

    def tag(rows: list[dict]) -> list[dict]:
        return [dict(segment=segment, **r) for r in rows]

    return dict(summary=summary, swaps=tag(swap_rows), ages=tag(age_rows), gaps=tag(gap_rows),
                scales=tag(scale_rows),
                samples=tag(sample_rows),
                frames=tag(frames), pairs=tag(pair_rows), correlations=tag(corr_rows),
                windows=tag(windows), worst=worst_rows)


def analyse_capture(capture: str, out_dir: Path | None = None) -> int:
    capture_cfg = io.load_capture_config(capture)
    name = capture_cfg["name"]
    out = out_dir or io.results_dir(name) / "failure_analysis"
    parts = [p for p in (analyse_segment(name, s, out) for s in io.segment_names(capture_cfg)) if p]
    if not parts:
        print(f"[{name}] nothing to analyse")
        return 1

    def collect(key: str) -> list[dict]:
        return [row for part in parts for row in part[key]]

    summaries = [p["summary"] for p in parts]
    _write_csv(out / "segments.csv", summaries)
    for key, filename in (("swaps", "swap_tests.csv"), ("ages", "epipolar_by_age.csv"),
                          ("gaps", "epipolar_by_gap.csv"), ("scales", "depth_scale_test.csv"),
                          ("samples", "sample_pairs.csv"), ("frames", "frames.csv"), ("pairs", "pairs.csv"),
                          ("correlations", "correlations.csv"), ("windows", "windows.csv")):
        _write_csv(out / filename, collect(key))
    plot_swaps(out / "swap_tests.png", collect("swaps"), {s["segment"]: s["floor_cm"] for s in summaries})
    write_report(out / "failure_analysis.md", name, summaries, collect("swaps"), collect("ages"),
                 collect("gaps"), collect("correlations"), collect("worst"))
    print(f"[{name}] wrote {out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("captures", nargs="+", help="capture names (configs/<capture>.json)")
    parser.add_argument("--out", type=Path, default=None,
                        help="output folder (default results/<capture>/failure_analysis; one capture only)")
    args = parser.parse_args(argv)
    if args.out is not None and len(args.captures) > 1:
        parser.error("--out needs exactly one capture")
    status = 0
    for capture in args.captures:
        try:
            status |= analyse_capture(capture, args.out)
        except FileNotFoundError as exc:
            print(f"[{capture}] skipped: {exc}")
            status = 1
    return status


if __name__ == "__main__":
    raise SystemExit(main())
