#!/usr/bin/env python
"""Quantitative evaluation of the default pipeline against pseudo-GT and ARKit.

    python scripts/evaluate.py cap01_14pro [more captures ...]

For every segment of every capture this compares the default-pipeline trajectory with

* each pseudo-GT in the cache (Pi3X, VGGT, MapAnything): Sim3 alignment of our
  trajectory to the reference, ATE (RMSE) and RPE over one reference sample and ~1 s;
* ARKit, the phone's own visual-inertial odometry: SE3 and Sim3;

and compares the references *with each other* on their common frames in the same way.
That cross-reference table is the noise floor of the "pseudo ground truth": an error of
ours against a reference means little when it is smaller than the disagreement between
that reference and the others. None of the references is ground truth.

Outputs in ``results/<capture>/evaluation/``: ``metrics.csv`` (every comparison),
``reference_steps.csv`` (step-by-step agreement of each pseudo-GT with ARKit),
``evaluation.md`` (tables), and per segment ``overlay_<segment>.png``,
``error_over_time_<segment>.png`` and ``reference_agreement_<segment>.png``.

**Units.** Pi3X and VGGT poses have an arbitrary scale, so an error measured in their
frame is not in centimetres. Every comparison aligns trajectory a onto reference b,
measures the error in b's frame and multiplies it by b's ``metric_scale``: 1 for a metric
reference (ARKit, MapAnything), and for Pi3X / VGGT the Sim3 scale that maps that
reference onto ARKit (``dtp.pipeline.set_metric_scales``). The factor belongs to the
reference and is the same whatever is compared with it, so all ``*_cm`` values are in one
unit system; it is the ``metric_scale`` column. The unit of a non-metric reference thus
comes from ARKit: such a reference is independent of ARKit in shape, not in scale.
Rotation errors need no conversion.

**Headline reference.** Pi3X (``pi3x_k``) when present, else the first pseudo-GT found,
else ARKit. Pi3X was fixed as the primary reference in the project plan before the
cross-reference table existed; the table is the check on that choice, not its source.

A capture with no pseudo-GT is evaluated against ARKit only; a segment without tracks
is skipped with a message.
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import diagnose, io, metrics  # noqa: E402
from dtp.pipeline import (PRIMARY_REFERENCE, load_config, load_references,  # noqa: E402
                          set_metric_scales,
                          load_segment, resolve_config, run_on_data)

COLORS = {"ours": "#000000", "pi3x_k": "#0072B2", "vggt": "#D55E00", "mapanything_k": "#009E73",
          "mapanything_kd": "#CC79A7", "arkit": "#E69F00"}
CSV_FIELDS = ["capture", "segment", "kind", "a", "b", "alignment", "n_frames", "scale", "ate_cm",
              "rpe_step_cm", "rpe_step_deg", "rpe_1s_cm", "rpe_1s_deg", "step_frames",
              "metric_scale", "headline"]
STEP_FIELDS = ["capture", "segment", "reference", "frame_a", "frame_b", "rot_err_deg",
               "length_ratio", "arkit_rot_deg", "arkit_len_cm"]


# ------------------------------------------------------------------ comparisons
def headline_reference(references: dict[str, io.Reference]) -> str:
    """The reference the headline numbers use: Pi3X, else the first pseudo-GT, else ARKit."""
    if PRIMARY_REFERENCE in references:
        return PRIMARY_REFERENCE
    pseudo = [name for name, ref in references.items() if ref.kind == "pseudo_gt"]
    return pseudo[0] if pseudo else "arkit"


def _row(segment: str, kind: str, a: str, b: str, m: dict) -> dict:
    """One table row from ``metrics.evaluate_trajectory`` output (a aligned onto b)."""
    step, second = m["rpe_step"] or {}, m["rpe_1s"] or {}
    return dict(segment=segment, kind=kind, a=a, b=b, reference=b, alignment=m["alignment"],
                n_frames=m["n_frames"], scale=m["scale"], ate_cm=m["ate_rmse_cm"],
                rpe_step_cm=step.get("trans_rmse_cm"), rpe_step_deg=step.get("rot_rmse_deg"),
                rpe_1s_cm=second.get("trans_rmse_cm"), rpe_1s_deg=second.get("rot_rmse_deg"),
                step_frames=step.get("delta_frames"), metric_scale=m["metric_scale"])


def estimate_rows(segment: str, T_est: np.ndarray, frames_est: np.ndarray,
                  references: dict[str, io.Reference], fps: float) -> list[dict]:
    """Our trajectory against every reference: Sim3 for pseudo-GT, SE3 and Sim3 for ARKit."""
    rows = []
    for name, ref in set_metric_scales(references).items():
        for mode in (("se3", "sim3") if ref.kind == "arkit" else ("sim3",)):
            try:
                m = metrics.evaluate_trajectory(T_est, frames_est, ref.T_wc, ref.frame_idx, mode,
                                                fps, ref.metric_scale, ref.translation_units)
            except ValueError:
                print(f"[{segment}] {name}: fewer than two common frames, skipped")
                break
            rows.append(_row(segment, "estimate", "ours", name, m))
    return rows


def cross_reference_rows(segment: str, references: dict[str, io.Reference], fps: float) -> list[dict]:
    """Every pair of references compared like an estimate: a Sim3-aligned onto b, common frames.

    Pairs are listed once, in the order of ``references`` (ARKit last, so it is always
    the target). The error is measured in b's frame and made metric with b's
    ``metric_scale``, exactly as for our own trajectory.
    """
    names = list(set_metric_scales(references))
    rows = []
    for k, a in enumerate(names):
        for b in names[k + 1:]:
            ra, rb = references[a], references[b]
            try:
                m = metrics.evaluate_trajectory(ra.T_wc, ra.frame_idx, rb.T_wc, rb.frame_idx, "sim3",
                                                fps, rb.metric_scale, rb.translation_units)
            except ValueError:
                continue
            rows.append(_row(segment, "cross_reference", a, b, m))
    return rows


def reference_step_rows(segment: str, references: dict[str, io.Reference]) -> list[dict]:
    """Step-by-step agreement of each pseudo-GT with ARKit, with no alignment at all.

    For neighbouring samples of a pseudo-GT: the angle between its relative rotation and
    ARKit's, and its step length divided by ARKit's, normalised by the median ratio of
    the segment (1 = that step has the typical scale). A reference that "breaks" shows
    it here at the frames where it happens, which a globally aligned ATE smears out.
    """
    arkit = references.get("arkit")
    rows = []
    if arkit is None:
        return rows
    for name, ref in references.items():
        if ref.kind != "pseudo_gt":
            continue
        i, j = metrics.match_frames(ref.frame_idx, arkit.frame_idx)
        if len(i) < 3:
            continue
        T_ref, T_ark, frames = ref.T_wc[i], arkit.T_wc[j], ref.frame_idx[i]
        steps = []
        for k in range(len(frames) - 1):
            rel_ref = diagnose.relative_pose(T_ref, k, k + 1)
            rel_ark = diagnose.relative_pose(T_ark, k, k + 1)
            ark_len, ark_rot = diagnose.motion_magnitude(rel_ark)
            steps.append((diagnose.pose_error(rel_ref, rel_ark)[1],
                          np.linalg.norm(rel_ref[:3, 3]) / max(ark_len, 1e-9), ark_rot, ark_len))
        steps = np.array(steps)
        steps[:, 1] /= np.median(steps[:, 1])
        for k, (rot, ratio, ark_rot, ark_len) in enumerate(steps):
            rows.append(dict(segment=segment, reference=name, frame_a=int(frames[k]),
                             frame_b=int(frames[k + 1]), rot_err_deg=float(rot),
                             length_ratio=float(ratio), arkit_rot_deg=float(ark_rot),
                             arkit_len_cm=100.0 * float(ark_len)))
    return rows


# ------------------------------------------------------------------ figures
def _aligned_pair(T_est, frames_est, ref: io.Reference, mode: str = "sim3"):
    """(aligned estimate, reference, frames) on the common frames, or None."""
    i, j = metrics.match_frames(frames_est, ref.frame_idx)
    if len(i) < 2:
        return None
    aligned, _ = metrics.align(T_est[i], ref.T_wc[j], mode)
    return aligned, ref.T_wc[j], np.asarray(frames_est)[i]


def _display_transform(ref: io.Reference, references: dict[str, io.Reference]):
    """Similarity (s, R, t) that shows a reference's frame in ARKit's metric world frame."""
    arkit = references.get("arkit")
    if arkit is None or ref.kind == "arkit":
        return 1.0, np.eye(3), np.zeros(3)
    i, j = metrics.match_frames(ref.frame_idx, arkit.frame_idx)
    if len(i) < 3:
        return 1.0, np.eye(3), np.zeros(3)
    a, b = ref.T_wc[i, :3, 3], arkit.T_wc[j, :3, 3]
    R, t, s = metrics.umeyama(a, b, with_scale=True)
    return s, R, t


def plot_overlay(path: Path, segment: str, T_est: np.ndarray, frames_est: np.ndarray,
                 references: dict[str, io.Reference]) -> None:
    """Our trajectory aligned to each reference: top-down (x-z) and side (x-y) views.

    One column per reference. Both curves are drawn in ARKit's world frame (metres; y is
    ARKit's vertical axis) by applying to both the similarity that best maps the
    reference onto ARKit, which changes neither their shape nor their difference.
    """
    names = list(references)
    fig, axes = plt.subplots(2, len(names), figsize=(3.4 * len(names), 6.4), squeeze=False)
    for col, name in enumerate(names):
        ref = references[name]
        pair = _aligned_pair(T_est, frames_est, ref)
        s, R, t = _display_transform(ref, references)
        for row, (i, j, label) in enumerate(((0, 2, "top-down: x, z (m)"), (0, 1, "side: x, y (m)"))):
            ax = axes[row, col]
            if pair is None:
                ax.text(0.5, 0.5, "no common frames", ha="center", transform=ax.transAxes)
                continue
            ours = s * pair[0][:, :3, 3] @ R.T + t
            theirs = s * pair[1][:, :3, 3] @ R.T + t
            marker = dict(marker="o", ms=3) if len(theirs) < 100 else {}
            ax.plot(theirs[:, i], theirs[:, j], color=COLORS.get(name, "#666666"), lw=1.6,
                    label=name, **marker)
            ax.plot(ours[:, i], ours[:, j], color=COLORS["ours"], lw=1.0, label="ours (Sim3-aligned)",
                    **marker)
            ax.plot(*theirs[0, [i, j]], marker="s", color=COLORS.get(name, "#666666"), ms=6)
            ax.set_aspect("equal", adjustable="datalim")
            ax.grid(alpha=0.3)
            ax.set_xlabel(label)
            if row == 0:
                ax.set_title(f"{name}", fontsize=10)
                ax.legend(fontsize=7, loc="best")
    fig.suptitle(f"{segment}: default pipeline (black) aligned to each reference. "
                 "References are not ground truth; square = start.", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_error_over_time(path: Path, segment: str, T_est: np.ndarray, frames_est: np.ndarray,
                         references: dict[str, io.Reference]) -> None:
    """Position error of every compared frame after alignment, against each reference."""
    fig, ax = plt.subplots(figsize=(9, 4))
    for name, ref in set_metric_scales(references).items():
        for mode in (("se3", "sim3") if ref.kind == "arkit" else ("sim3",)):
            pair = _aligned_pair(T_est, frames_est, ref, mode)
            if pair is None:
                continue
            aligned, target, frames = pair
            err = 100.0 * ref.metric_scale * np.linalg.norm(aligned[:, :3, 3] - target[:, :3, 3], axis=1)
            style = dict(ls="--") if mode == "se3" else {}
            marker = dict(marker="o", ms=3) if len(frames) < 100 else {}
            ax.plot(frames - frames_est[0], np.maximum(err, 1e-2), color=COLORS.get(name, "#666666"),
                    lw=1.3, label=f"{name} ({mode.upper()})", **style, **marker)
    ax.set_yscale("log")
    ax.set_xlabel("frame in segment")
    ax.set_ylabel("position error after alignment (cm, log)")
    ax.set_title(f"{segment}: error of the default pipeline over time, per reference "
                 "(references are not ground truth)", fontsize=10)
    ax.grid(alpha=0.3, which="both")
    ax.legend(fontsize=8, ncol=2)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_reference_agreement(path: Path, segment: str, step_rows: list[dict]) -> None:
    """Per-step disagreement of each pseudo-GT with ARKit: rotation and relative step length."""
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    first = step_rows[0]["reference"]
    for name in dict.fromkeys(r["reference"] for r in step_rows):
        rows = [r for r in step_rows if r["reference"] == name]
        x = [0.5 * (r["frame_a"] + r["frame_b"]) for r in rows]
        axes[0].plot(x, [r["rot_err_deg"] for r in rows], marker="o", ms=3, lw=1.2,
                     color=COLORS.get(name, "#666666"), label=name)
        axes[1].plot(x, [r["length_ratio"] for r in rows], marker="o", ms=3, lw=1.2,
                     color=COLORS.get(name, "#666666"), label=name)
        if name == first:
            axes[2].plot(x, [r["arkit_rot_deg"] for r in rows], color=COLORS["arkit"], marker="o", ms=3)
    axes[0].set_ylabel("rotation difference\nto ARKit per step (deg)")
    axes[1].set_ylabel("step length / ARKit's\n(median = 1, log)")
    axes[1].set_yscale("log")
    axes[1].axhline(1.0, color="#999999", lw=0.8)
    axes[2].set_ylabel("ARKit rotation\nper step (deg)")
    axes[2].set_xlabel("global frame index")
    axes[0].legend(fontsize=8, ncol=4)
    for ax in axes:
        ax.grid(alpha=0.3, which="both")
    axes[0].set_title(f"{segment}: where each pseudo-GT agrees with ARKit, step by step "
                      "(no alignment involved)", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


# ------------------------------------------------------------------ report
def _fmt(value, digits: int = 2) -> str:
    return "-" if value is None or not np.isfinite(value) else f"{value:.{digits}f}"


def _estimate_table(rows: list[dict], headline: dict[str, str]) -> list[str]:
    out = ["| segment | reference | alignment | frames | ATE cm | RPE step cm | RPE step deg | "
           "RPE 1 s cm | RPE 1 s deg | Sim3 scale (ours -> reference) | "
           "metric factor of the reference |",
           "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in rows:
        name = f"**{r['b']}**" if headline[r["segment"]] == r["b"] else r["b"]
        out.append(f"| {r['segment']} | {name} | {r['alignment']} | {r['n_frames']} | {_fmt(r['ate_cm'])} | "
                   f"{_fmt(r['rpe_step_cm'])} | {_fmt(r['rpe_step_deg'], 3)} | {_fmt(r['rpe_1s_cm'])} | "
                   f"{_fmt(r['rpe_1s_deg'], 3)} | {_fmt(r['scale'], 4)} | {_fmt(r['metric_scale'], 4)} |")
    return out


def _matrix(segment: str, est_rows: list[dict], cross_rows: list[dict], key: str, digits: int) -> list[str]:
    """Symmetric table of one metric between all trajectories of a segment (ours included)."""
    value = {}
    for r in cross_rows:
        if r["segment"] == segment:
            value[(r["a"], r["b"])] = value[(r["b"], r["a"])] = r[key]
    for r in est_rows:
        if r["segment"] == segment and r["alignment"] == "sim3":
            value[("ours", r["b"])] = value[(r["b"], "ours")] = r[key]
    names = list(dict.fromkeys(n for pair in value for n in pair))
    names = [n for n in names if n != "ours"] + (["ours"] if "ours" in names else [])
    out = ["| | " + " | ".join(names) + " |", "|---|" + "---:|" * len(names)]
    for a in names:
        cells = ["-" if a == b else _fmt(value.get((a, b)), digits) for b in names]
        out.append(f"| {a} | " + " | ".join(cells) + " |")
    return out


def _step_summary(step_rows: list[dict]) -> list[str]:
    out = ["| segment | reference | steps | rotation diff median deg | max deg | at frames | "
           "steps with length off by > 1.5x | first such step |",
           "|---|---|---:|---:|---:|---|---:|---|"]
    keys = dict.fromkeys((r["segment"], r["reference"]) for r in step_rows)
    for segment, name in keys:
        rows = [r for r in step_rows if r["segment"] == segment and r["reference"] == name]
        rot = np.array([r["rot_err_deg"] for r in rows])
        ratio = np.array([r["length_ratio"] for r in rows])
        off = (ratio > 1.5) | (ratio < 1 / 1.5)
        worst = rows[int(rot.argmax())]
        first = rows[int(off.argmax())] if off.any() else None
        out.append(f"| {segment} | {name} | {len(rows)} | {np.median(rot):.2f} | {rot.max():.2f} | "
                   f"{worst['frame_a']}-{worst['frame_b']} | {int(off.sum())} | "
                   f"{'-' if first is None else str(first['frame_a']) + '-' + str(first['frame_b'])} |")
    return out


def write_report(path: Path, capture: str, est_rows: list[dict], cross_rows: list[dict],
                 step_rows: list[dict], headline: dict[str, str], segments: list[str]) -> None:
    """``evaluation.md``: headline table, all comparisons, cross-reference tables."""
    lines = [f"# {capture}: evaluation of the default pipeline", "",
             "Written by `scripts/evaluate.py`. **No reference here is ground truth**: `pi3x_k`,",
             "`vggt` and `mapanything_*` are poses predicted by 3D models on about every 10th frame",
             "(pseudo ground truth), `arkit` is the phone's own visual-inertial odometry.", "",
             "All `cm` values are RMSE in centimetres. A trajectory is aligned onto the reference and",
             "the error is measured in the reference's frame. Pi3X and VGGT have no metric scale, so",
             "their frame is made metric with one factor per reference and segment: the Sim3 scale",
             "that maps that reference onto ARKit (last column of the full table; 1 for metric",
             "references). The factor does not depend on what is compared with the reference. So",
             "Pi3X and VGGT are independent of ARKit in the shape of the path, not in its scale, and",
             "for a reference that breaks (VGGT on hard) the factor is as unreliable as the",
             "reference. `scripts/run_pipeline.py` prints the same numbers.", "",
             "## Headline", "",
             "Rule: Pi3X (`pi3x_k`) when present, else the first pseudo-GT, else ARKit. Pi3X was",
             "fixed as primary in the project plan before the cross-reference table below existed.",
             "\"Floor\" is the same metric between the headline reference and ARKit: two references",
             "that are both meant to be the truth differ by that much, so a smaller error of ours",
             "cannot be told from reference error.", "",
             "| segment | headline reference | ATE cm | RPE step cm / deg | RPE 1 s cm / deg | "
             "floor: reference vs ARKit, ATE cm | floor RPE step cm / deg | ATE vs ARKit SE3 cm | "
             "ATE vs ARKit Sim3 cm (scale) |",
             "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for segment in segments:
        rows = {(r["b"], r["alignment"]): r for r in est_rows if r["segment"] == segment}
        name = headline[segment]
        h = rows.get((name, "sim3"))
        if h is None:
            continue
        floor = next((r for r in cross_rows if r["segment"] == segment and r["a"] == name
                      and r["b"] == "arkit"), None)
        se3, sim3 = rows.get(("arkit", "se3")), rows.get(("arkit", "sim3"))
        lines.append(
            f"| {segment} | {name} | {_fmt(h['ate_cm'])} | {_fmt(h['rpe_step_cm'])} / {_fmt(h['rpe_step_deg'], 3)} | "
            f"{_fmt(h['rpe_1s_cm'])} / {_fmt(h['rpe_1s_deg'], 3)} | "
            + (f"{_fmt(floor['ate_cm'])} | {_fmt(floor['rpe_step_cm'])} / {_fmt(floor['rpe_step_deg'], 3)} | "
               if floor else "- | - | ")
            + f"{_fmt(se3['ate_cm']) if se3 else '-'} | "
            + (f"{_fmt(sim3['ate_cm'])} ({_fmt(sim3['scale'], 4)}) |" if sim3 else "- |"))
    if all(headline[s] == "arkit" for s in segments):
        lines += ["", "No pseudo-GT was found in the cache for this capture, so the only reference is",
                  "ARKit. Drop `traj_pgt_<model>.npz` files into `cache/<capture>/<segment>/` and rerun."]
    lines += ["", "## Our trajectory against every reference", "", *_estimate_table(est_rows, headline), ""]
    if cross_rows:
        lines += ["## How far the references agree with each other (the noise floor)", "",
                  "Sim3 ATE (cm) between every pair of trajectories on their common frames; `ours` is",
                  "included for comparison. A reference is corroborated on a segment when it agrees",
                  "with other, independently produced trajectories; a reference that is far from all",
                  "the others while those agree among themselves is the one that is off.", ""]
        for segment in segments:
            if not any(r["segment"] == segment for r in cross_rows):
                continue
            lines += [f"### {segment}: ATE (cm)", "", *_matrix(segment, est_rows, cross_rows, "ate_cm", 2), "",
                      f"### {segment}: RPE over one reference step, rotation (deg)", "",
                      *_matrix(segment, est_rows, cross_rows, "rpe_step_deg", 3), ""]
    if step_rows:
        lines += ["## Where each pseudo-GT departs from ARKit, step by step", "",
                  "No alignment: the relative motion between neighbouring pseudo-GT samples is compared",
                  "with ARKit's. \"Length off\" counts steps whose length, relative to ARKit's, differs",
                  "from the segment's median ratio by more than 1.5x. ARKit is the phone's visual-inertial",
                  "odometry; its rotation is the most trustworthy quantity available here, but it is still a",
                  "reference. Figures: `reference_agreement_<segment>.png`.", "",
                  *_step_summary(step_rows), ""]
    lines += ["## Figures", ""]
    for segment in segments:
        lines.append(f"- `overlay_{segment}.png`, `error_over_time_{segment}.png`"
                     + (f", `reference_agreement_{segment}.png`"
                        if any(r["segment"] == segment for r in step_rows) else ""))
    path.write_text("\n".join(lines) + "\n")


# ------------------------------------------------------------------ main
def default_trajectory(capture: str, segment: str):
    """(T_wc, frame_idx, timestamps, data) of the default pipeline, reusing a saved run.

    ``results/<capture>/<segment>/traj_default.npz`` is used when it was produced with
    the current default config; otherwise the pipeline is run (not saved here).
    """
    import json

    data = load_segment(capture, segment)
    cfg = resolve_config(load_config(), data.capture_cfg)
    saved = io.results_dir(capture, segment) / "traj_default.npz"
    if saved.is_file():
        with np.load(saved) as z:
            if json.loads(str(z["info"]))["config"] == cfg and np.array_equal(z["frame_idx"], data.frame_idx):
                return z["T_wc"], z["frame_idx"], z["timestamps"], data
    result = run_on_data(data)
    return result.T_wc, result.frame_idx, result.timestamps, data


def evaluate_capture(capture: str) -> int:
    capture_cfg = io.load_capture_config(capture)
    name = capture_cfg["name"]
    out = io.results_dir(name) / "evaluation"
    est_rows, cross_rows, step_rows, headline, done = [], [], [], {}, []
    for segment in io.segment_names(capture_cfg):
        try:
            T_est, frames, timestamps, data = default_trajectory(name, segment)
        except FileNotFoundError as exc:
            print(f"[{name}/{segment}] skipped: {exc}")
            continue
        out.mkdir(parents=True, exist_ok=True)
        fps = 1.0 / float(np.median(np.diff(timestamps)))
        references = load_references(name, segment, data)
        if not any(ref.kind == "pseudo_gt" for ref in references.values()):
            print(f"[{name}/{segment}] no pseudo-GT in {io.cache_dir(name, segment)}: ARKit only")
        headline[segment] = headline_reference(references)
        est_rows += estimate_rows(segment, T_est, frames, references, fps)
        cross_rows += cross_reference_rows(segment, references, fps)
        steps = reference_step_rows(segment, references)
        step_rows += steps
        plot_overlay(out / f"overlay_{segment}.png", segment, T_est, frames, references)
        plot_error_over_time(out / f"error_over_time_{segment}.png", segment, T_est, frames, references)
        if steps:
            plot_reference_agreement(out / f"reference_agreement_{segment}.png", segment, steps)
        done.append(segment)
        print(f"[{name}/{segment}] headline {headline[segment]}: ATE "
              f"{next(r['ate_cm'] for r in est_rows if r['segment'] == segment and r['b'] == headline[segment] and r['alignment'] == 'sim3'):.2f} cm")
    if not done:
        print(f"[{name}] nothing to evaluate")
        return 1

    with open(out / "metrics.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore")
        writer.writeheader()
        for r in est_rows + cross_rows:
            writer.writerow(dict(r, capture=name,
                                 headline=int(r["kind"] == "estimate" and r["b"] == headline[r["segment"]]
                                              and r["alignment"] == "sim3")))
    if step_rows:
        with open(out / "reference_steps.csv", "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=STEP_FIELDS)
            writer.writeheader()
            writer.writerows(dict(r, capture=name) for r in step_rows)
    write_report(out / "evaluation.md", name, est_rows, cross_rows, step_rows, headline, done)
    print(f"[{name}] wrote {out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("captures", nargs="+", help="capture names (configs/<capture>.json)")
    args = parser.parse_args(argv)
    status = 0
    for capture in args.captures:
        try:
            status |= evaluate_capture(capture)
        except FileNotFoundError as exc:
            print(f"[{capture}] skipped: {exc}")
            status = 1
    return status


if __name__ == "__main__":
    raise SystemExit(main())
