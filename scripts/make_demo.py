#!/usr/bin/env python
"""Demo videos: progressive 3D reconstruction with the estimated trajectory, and the 3D tracks.

    python scripts/make_demo.py cap01_14pro
    python scripts/make_demo.py cap01_14pro --segment hard --variants fusion

For every segment the default pipeline is run (``dtp.pipeline.run_segment``, the same call
that writes ``results/<capture>/<segment>/traj_default.npz``), and its poses, and only
its poses, place the LiDAR depth maps in space. Output, in ``results/<capture>/demo/``:

    demo_<segment>_fusion.mp4    the reconstruction growing frame by frame, the estimated
                                 trajectory and current camera on top, the RGB frame inset
    demo_<segment>_tracks.mp4    the 3D points the pose solver used at each frame (RANSAC
                                 inliers green, rejected red) with short tails, in 3D and
                                 in the RGB inset
    still_<segment>_progress.png / _final.png / _tracks.png     stills for the report
    demo_<segment>.json          trajectory, settings and metrics behind the video

Reference trajectories (ARKit, the primary pseudo-GT if present) are drawn as thin lines,
aligned to the estimate for display only. They are references, not ground truth, and
are never used for fusion. Nothing is tuned per scene: voxel size, view distance and
the camera symbol's size are derived from the data (see ``notes/demo.md``).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import fusion, io, metrics, viz  # noqa: E402
from dtp.geometry import backproject_depth  # noqa: E402
from dtp.pipeline import evaluate, load_references, load_segment, run_on_data  # noqa: E402

TITLE_SECONDS = 3.0
HOLD_SECONDS = 1.0
SWING_SECONDS = 5.0
DRIFT_DEG = 15.0          # the view turns from -DRIFT_DEG to +DRIFT_DEG while the scene grows
SWING_DEG = 40.0          # and swings this far to either side at the end
INSET_WIDTH = 0.30        # RGB inset width as a fraction of the frame width
# Parts of the frame free of title, legend and inset: the band under the inset, or the
# block to its left. The view uses whichever shows the scene larger.
SAFE_AREAS = ((0.03, 0.47, 0.97, 0.81), (0.03, 0.12, 0.66, 0.81))
TAIL_FRAMES = 8           # length of the track tails, in source frames
PNG_MAX_BYTES = 1_400_000
PSEUDO_GT_NAMES = {"pi3x_k": "Pi3X", "vggt": "VGGT", "mapanything_k": "MapAnything (K)",
                   "mapanything_kd": "MapAnything (K + depth)"}


# ------------------------------------------------------------------ small helpers
class VideoWriter:
    """H.264 mp4 writer (ffmpeg through imageio-ffmpeg; OpenCV's mp4v if that is missing)."""

    def __init__(self, path: Path, size: tuple[int, int], fps: float):
        self.path, self.count = path, 0
        try:
            import imageio_ffmpeg
            self._ffmpeg = imageio_ffmpeg.write_frames(
                str(path), size, fps=fps, codec="libx264", pix_fmt_out="yuv420p", quality=None,
                macro_block_size=2, output_params=["-crf", "20", "-preset", "medium"])
            self._ffmpeg.send(None)
            self._cv = None
        except ImportError:
            self._ffmpeg = None
            self._cv = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)

    def write(self, frame: np.ndarray, repeat: int = 1) -> None:
        for _ in range(repeat):
            if self._ffmpeg is not None:
                self._ffmpeg.send(np.ascontiguousarray(frame))
            else:
                self._cv.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
            self.count += 1

    def close(self) -> None:
        if self._ffmpeg is not None:
            self._ffmpeg.close()
        else:
            self._cv.release()


def save_png(path: Path, image: np.ndarray, max_bytes: int = PNG_MAX_BYTES) -> tuple[int, int]:
    """Write an RGB image as PNG, shrinking it in 15 % steps until the file is under ``max_bytes``."""
    while True:
        ok, data = cv2.imencode(".png", cv2.cvtColor(image, cv2.COLOR_RGB2BGR),
                                [cv2.IMWRITE_PNG_COMPRESSION, 9])
        if not ok:
            raise IOError(f"cannot encode {path}")
        if len(data) <= max_bytes or image.shape[1] < 400:
            path.write_bytes(data.tobytes())
            return image.shape[1], image.shape[0]
        image = cv2.resize(image, None, fx=0.85, fy=0.85, interpolation=cv2.INTER_AREA)


def reference_label(name: str, kind: str) -> str:
    if kind == "arkit":
        return "ARKit (phone's own odometry)"
    return f"{PSEUDO_GT_NAMES.get(name, name)} pseudo-GT"


def method_name(cfg: dict, tracks_meta: dict) -> str:
    """One line describing the pipeline setting, built from the config that was run."""
    depth = "LiDAR depth" if cfg["depth"]["source"] == "lidar" else f"{cfg['depth']['source']} depth"
    tracker = str(tracks_meta.get("tracker") or tracks_meta.get("model") or "CoTracker3")
    tracker = "CoTracker3" if "cotracker" in tracker.lower() else tracker
    solver = {"ransac_kabsch": "RANSAC-Kabsch", "kabsch": "Kabsch"}.get(cfg["solver"]["method"],
                                                                      cfg["solver"]["method"])
    return f"{depth} + {tracker} + {solver}, {cfg['chaining']['mode']} chaining"


def metric_summary(evaluation: dict) -> list[dict]:
    """Headline numbers per reference: pseudo-GT after Sim3 alignment, ARKit after SE3."""
    rows = []
    for name, entry in evaluation.items():
        mode = "se3" if entry["kind"] == "arkit" else "sim3"
        m = entry[mode]
        second = m["rpe_1s"] or {}
        rows.append(dict(reference=name, kind=entry["kind"], label=reference_label(name, entry["kind"]),
                         alignment=mode, n_frames=m["n_frames"], ate_rmse_cm=m["ate_rmse_cm"],
                         rpe_1s_trans_cm=second.get("trans_rmse_cm"),
                         rpe_1s_rot_deg=second.get("rot_rmse_deg")))
    return rows


def metric_text(row: dict) -> str:
    mode = {"se3": "SE3", "sim3": "Sim3"}[row["alignment"]]
    text = f"ATE {row['ate_rmse_cm']:.2f} cm ({mode}, {row['n_frames']} frames)"
    if row["rpe_1s_trans_cm"] is not None:
        text += f", RPE over 1 s {row['rpe_1s_trans_cm']:.2f} cm / {row['rpe_1s_rot_deg']:.2f} deg"
    return text


def aligned_reference(ref: io.Reference, result) -> tuple[np.ndarray, np.ndarray]:
    """Reference camera positions moved onto the estimate (display only).

    Returns ``(positions (M,3), rows (M,))`` where ``rows`` index the estimate's frames.
    ARKit is metric, so a rigid (SE3) fit is used; a pseudo-GT has its own scale (Sim3).
    """
    i_est, i_ref = metrics.match_frames(result.frame_idx, ref.frame_idx)
    mode = "se3" if ref.kind == "arkit" else "sim3"
    aligned, _ = metrics.align(ref.T_wc[i_ref], result.T_wc[i_est], mode)
    return aligned[:, :3, 3], i_est


def compare_with_saved(result) -> dict:
    """Where the demo's trajectory comes from, and how it compares with the saved default run."""
    path = io.results_dir(result.capture, result.segment) / "traj_default.npz"
    record = dict(source="dtp.pipeline.run_on_data with configs/default.json, run by make_demo.py",
                  saved_file=None)
    if path.is_file():
        saved = np.load(path)["T_wc"]
        same_shape = saved.shape == result.T_wc.shape
        record.update(saved_file=str(path.relative_to(io.REPO_ROOT)),
                      saved_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                      max_abs_difference_to_saved=float(np.abs(saved - result.T_wc).max())
                      if same_shape else None)
    return record


# ------------------------------------------------------------------ one segment
def scene_setup(data, result, cfg: dict, n: int, size: tuple[int, int], up_mode: str,
                voxel: float | None):
    """Scene-dependent settings from the first ``n`` frames: masks, voxel size, up direction, view."""
    limits = dict(min_conf=cfg["filters"]["lidar_conf_min"] or 0, max_depth=cfg["filters"]["depth_max"] or np.inf,
                  min_depth=cfg["filters"]["depth_min"], edge_tol=cfg["filters"]["edge_tol"],
                  edge_px=int(data.capture_cfg.get("depth", {}).get("edge_px", 2)))
    sample = np.unique(np.linspace(0, n - 1, min(n, 24)).astype(int))
    depths, cloud = [], []
    for i in sample:
        depth = fusion.clean_depth(data.depth[i], None if data.conf is None else data.conf[i], **limits)
        points = backproject_depth(depth, data.K_depth[i]).reshape(*depth.shape, 3)[::3, ::3].reshape(-1, 3)
        points = points[points[:, 2] > 0]
        depths.append(points[:, 2])
        cloud.append(points @ result.T_wc[i, :3, :3].T + result.T_wc[i, :3, 3])
    depths, cloud = np.concatenate(depths), np.concatenate(cloud)
    if voxel is None:
        voxel = fusion.auto_voxel_size(depths, data.K_depth[0][0, 0])
    gravity = data.T_wc_arkit[0, :3, :3].T @ np.array([0.0, 1.0, 0.0]) if up_mode == "gravity" else None
    up = viz.scene_up(result.T_wc[:n], gravity)
    view = viz.ViewPath(cloud, result.T_wc[:n, :3, 3], up, viz.scene_heading(result.T_wc[:n], up),
                        max_azimuth_deg=DRIFT_DEG + SWING_DEG, width=size[0], height=size[1],
                        safe_areas=SAFE_AREAS)
    return limits, voxel, float(np.median(depths)), up, view


def render_segment(capture: str, segment: str, variants: list[str], out_dir: Path,
                   size: tuple[int, int], stride: int | None, up_mode: str, voxel: float | None,
                   max_frames: int | None) -> dict:
    started = time.time()
    data = load_segment(capture, segment)
    result = run_on_data(data)
    cfg = result.config
    references = load_references(capture, segment, data)
    evaluation = evaluate(result, references)
    rows = metric_summary(evaluation)
    if not any(row["kind"] == "pseudo_gt" for row in rows):
        print(f"[{segment}] no pseudo-GT in {io.cache_dir(capture, segment)}: showing ARKit only")
    n = len(result.T_wc) if max_frames is None else min(max_frames, len(result.T_wc))
    fps = 1.0 / float(np.median(np.diff(result.timestamps)))
    stride = stride or max(1, int(round(fps / 15.0)))
    out_fps = fps / stride
    limits, voxel, median_depth, up, view = scene_setup(data, result, cfg, n, size, up_mode, voxel)
    volume = fusion.TSDFVolume(voxel)
    print(f"[{segment}] {n} frames at {fps:.1f} fps, render every {stride}; voxel {voxel * 1000:.0f} mm "
          f"(median depth {median_depth:.2f} m), view distance {view.distance:.2f} m")

    # trajectories to draw: the estimate, plus references aligned to it (display only)
    path = result.T_wc[:, :3, 3]
    pseudo = [name for name, entry in evaluation.items() if entry["kind"] == "pseudo_gt"][:1]
    shown = pseudo + [name for name in evaluation if name == "arkit"]
    reference_lines = {name: aligned_reference(references[name], result) for name in shown}
    by_name = {row["reference"]: row for row in rows}
    legend_refs = [(f"{by_name[name]['label']}: {metric_text(by_name[name])}",
                    viz.COLORS[references[name].kind], "thin") for name in reference_lines]
    note = "thin lines: references aligned to the estimate for display; not ground truth"

    # the points the solver used (tracks variant)
    do_fusion, do_tracks = "fusion" in variants, "tracks" in variants
    track_info = None
    if do_tracks:
        labels = viz.solver_point_labels(result.lifted.X, result.valid, cfg["chaining"], cfg["solver"])
        world = viz.to_world(result.lifted.X, result.T_wc)
        world[~result.valid] = np.nan
        uv = np.where(result.lifted.tracked[:, :, None], data.tracks.uv, np.nan)
        recount = (labels[1:] == viz.INLIER).sum(axis=1)
        pipeline_count = np.array([pair["inlier_count"] for pair in result.info["pairs"]])
        track_info = dict(tail_frames=TAIL_FRAMES,
                          inlier_observations=int((labels[1:] == viz.INLIER).sum()),
                          rejected_observations=int((labels[1:] == viz.REJECTED).sum()),
                          pairs_with_inlier_count_equal_to_pipeline=int((recount == pipeline_count).sum()),
                          n_pairs=int(len(pipeline_count)))
        label_colors = np.array([viz.COLORS["muted"], viz.COLORS["inlier"], viz.COLORS["rejected"]], np.uint8)

    method = method_name(cfg, data.tracks.meta)
    device = data.capture_cfg.get("device", "")
    seconds = float(result.timestamps[n - 1] - result.timestamps[0])
    masks = (f"LiDAR confidence >= {limits['min_conf']}, depth < {limits['max_depth']:g} m, "
             f"depth edges removed")

    def card(headline: str) -> np.ndarray:
        text, muted = viz.COLORS["text"], viz.COLORS["muted"]
        lines = [("Camera pose estimation from depth and point tracking", 1.0, text),
                 (headline, 0.75, viz.COLORS["estimate"]), ("", 0, text),
                 (f"capture {capture}, segment {segment}: {n} frames, {seconds:.1f} s at {fps:.0f} fps"
                  + (f" ({device})" if device else ""), 0.6, text),
                 (f"method: {method}", 0.6, text), ("", 0, text),
                 ("Estimated trajectory against the available references (none is ground truth):", 0.55, muted)]
        lines += [(f"  {row['label']}: {metric_text(row)}", 0.55, text) for row in rows]
        if not any(row["kind"] == "pseudo_gt" for row in rows):
            lines.append(("  no pseudo-GT available for this segment", 0.55, muted))
        lines += [("", 0, text),
                  (f"Fusion: TSDF, {voxel * 1000:.0f} mm voxels, {masks}.", 0.5, muted),
                  ("Depth maps are placed with the estimated poses only; references are drawn for comparison.",
                   0.5, muted)]
        return viz.title_card(lines, *size)

    writers, stills = {}, {}
    headlines = {"fusion": "Progressive 3D reconstruction with the estimated camera trajectory",
                 "tracks": "The 3D points used for pose estimation"}
    for variant in variants:
        writers[variant] = VideoWriter(out_dir / f"demo_{segment}_{variant}.mp4", size, out_fps)
        writers[variant].write(card(headlines[variant]), repeat=int(round(TITLE_SECONDS * out_fps)))

    renderer = viz.Renderer(*size)
    light = -view.direction(0.0) + 0.6 * up
    frustum_depth = 0.05 * view.distance
    inset_w = int(round(INSET_WIDTH * size[0] / 2)) * 2
    rgb_h, rgb_w = data.rgb.hw
    inset_hw = (int(round(inset_w * rgb_h / rgb_w)), inset_w)
    depth_hw = data.depth.shape[1:]
    rendered = list(range(0, n, stride))
    if rendered[-1] != n - 1:
        rendered.append(n - 1)
    progress_at = {rendered[int(round(q * (len(rendered) - 1)))]: q for q in (0.25, 0.5, 0.75, 1.0)}
    tracks_still_at = rendered[int(round(0.6 * (len(rendered) - 1)))]

    def draw_scene(azimuth: float, surface, centred: bool = False) -> None:
        """Start a frame and draw the lit surface points."""
        xyz, colour, normals = surface
        renderer.begin(view.camera(azimuth, centred))
        renderer.points(xyz, viz.lambert(colour, normals, light), voxel)

    def draw_paths(i: int) -> None:
        renderer.polyline(path[:i + 1], viz.COLORS["estimate"], 4, outline=True)
        for name, (positions, frames) in reference_lines.items():   # thin, on top of the estimate
            upto = positions[frames <= i]
            renderer.polyline(upto, viz.COLORS[references[name].kind], 1)
            if references[name].kind == "pseudo_gt":
                renderer.dots(upto, viz.COLORS["pseudo_gt"], 2)
        renderer.frustum(result.T_wc[i], data.K_depth[i], depth_hw, frustum_depth, viz.COLORS["estimate"])

    def fusion_overlay(i: int, n_points: int, picture: np.ndarray | None) -> np.ndarray:
        draw_paths(i)
        renderer.title("Progressive reconstruction: LiDAR depth fused with the estimated poses",
                       f"{capture} / {segment}   |   {method}")
        status = (f"frame {i + 1}/{n}   t = {result.timestamps[i] - result.timestamps[0]:.1f} s   "
                  f"{n_points / 1000:.0f}k surface points, {voxel * 1000:.0f} mm voxels   |   {note}")
        renderer.legend([("estimated trajectory and current camera", viz.COLORS["estimate"], "line")]
                        + legend_refs, status)
        if picture is not None:
            renderer.inset(picture, label="RGB input")
        return renderer.image.copy()

    def tracks_overlay(i: int, picture: np.ndarray | None) -> np.ndarray:
        renderer.mute()
        renderer.polyline(path[:i + 1], viz.COLORS["estimate"], 2, outline=True)
        renderer.frustum(result.T_wc[i], data.K_depth[i], depth_hw, frustum_depth, viz.COLORS["estimate"])
        used = labels[i] != viz.UNUSED
        first = max(0, i - TAIL_FRAMES + 1)
        colours = label_colors[labels[i, used]]
        renderer.tracks(world[first:i + 1, used], colours)
        pair = result.info["pairs"][max(i, 1) - 1]
        renderer.title("3D points used by the pose solver, placed with the estimated poses",
                       f"{capture} / {segment}   |   {method}")
        n_in, n_out = int((labels[i] == viz.INLIER).sum()), int((labels[i] == viz.REJECTED).sum())
        status = (f"frame {i + 1}/{n}   pair {pair['a']} -> {pair['b']}: {n_in + n_out} filtered points shared, "
                  f"{n_in} inliers   |   tails: last {TAIL_FRAMES} frames")
        renderer.legend([(f"RANSAC inlier, used for the pose ({n_in})", viz.COLORS["inlier"], "dot"),
                         (f"rejected by RANSAC ({n_out})", viz.COLORS["rejected"], "dot"),
                         ("estimated trajectory and current camera", viz.COLORS["estimate"], "line")], status)
        if picture is not None:
            marked = viz.draw_tracks_2d(picture, uv[first:i + 1, used], colours, scale=inset_hw[1] / rgb_w)
            renderer.inset(marked, label="RGB input with the same points")
        return renderer.image.copy()

    # ---- main loop: fuse every frame, render every `stride`-th
    surface, picture = None, None
    for i in range(n):
        frame = data.rgb[i]
        depth = fusion.clean_depth(data.depth[i], None if data.conf is None else data.conf[i], **limits)
        small = cv2.resize(frame, (depth_hw[1], depth_hw[0]), interpolation=cv2.INTER_AREA)
        volume.integrate(depth, data.K_depth[i], result.T_wc[i], small)
        if i not in rendered:
            continue
        picture = cv2.resize(frame, (inset_hw[1], inset_hw[0]), interpolation=cv2.INTER_AREA)
        surface = volume.surface(min_weight=2 if i > 0 else 1)
        azimuth = -DRIFT_DEG + 2 * DRIFT_DEG * i / max(n - 1, 1)
        draw_scene(azimuth, surface)
        scene_image = renderer.image.copy()
        if do_fusion:
            image = fusion_overlay(i, len(surface[0]), picture)
            writers["fusion"].write(image)
            if i in progress_at:
                stills[progress_at[i]] = image
        if do_tracks:
            renderer.image = scene_image
            image = tracks_overlay(i, picture)
            writers["tracks"].write(image)
            if i == tracks_still_at:
                stills["tracks"] = image
        if rendered.index(i) % 40 == 0:
            print(f"[{segment}] frame {i + 1}/{n}: {len(volume) / 1000:.0f}k voxels, "
                  f"{len(surface[0]) / 1000:.0f}k surface points, {time.time() - started:.0f} s", flush=True)

    # ---- ending: hold, then swing around the finished reconstruction
    last = n - 1
    surface = volume.surface(min_weight=2)
    n_swing = int(round(SWING_SECONDS * out_fps))
    azimuths = [DRIFT_DEG] * int(round(HOLD_SECONDS * out_fps)) + [
        DRIFT_DEG + SWING_DEG * np.sin(2 * np.pi * s) for s in np.linspace(0, 1, n_swing)]
    for azimuth in azimuths:
        draw_scene(azimuth, surface)
        scene_image = renderer.image.copy()
        if do_fusion:
            writers["fusion"].write(fusion_overlay(last, len(surface[0]), None))
        if do_tracks:
            renderer.image = scene_image
            writers["tracks"].write(tracks_overlay(last, None))
    if do_fusion:
        draw_scene(0.0, surface, centred=True)
        stills["final"] = fusion_overlay(last, len(surface[0]), None)
    for writer in writers.values():
        writer.close()

    # ---- stills
    outputs = {variant: writers[variant].path.name for variant in variants}
    if do_fusion:
        tiles = []
        for q in (0.25, 0.5, 0.75, 1.0):
            tile = stills[q].copy()
            cv2.putText(tile, f"{int(q * 100)} % of the clip", (size[0] - 250, size[1] - 24), viz.FONT, 0.9,
                        viz.COLORS["text"], 1, cv2.LINE_AA)
            tiles.append(tile)
        grid = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])
        grid = cv2.resize(grid, None, fx=0.75, fy=0.75, interpolation=cv2.INTER_AREA)
        for key, image in (("progress", grid), ("final", stills["final"])):
            name = f"still_{segment}_{key}.png"
            outputs[f"still_{key}"] = dict(file=name, size=save_png(out_dir / name, image))
    if do_tracks:
        name = f"still_{segment}_tracks.png"
        outputs["still_tracks"] = dict(file=name, size=save_png(out_dir / name, stills["tracks"]))

    record = dict(
        capture=capture, segment=segment, method=method,
        trajectory=compare_with_saved(result), config=cfg,
        n_frames=n, frames_in_segment=int(len(result.T_wc)), source_fps=fps,
        n_failed_pairs=result.info["n_failed_pairs"],
        metrics=rows,
        metrics_note="references are not ground truth; pseudo-GT after Sim3 alignment, ARKit after SE3",
        references_drawn={name: ("se3" if references[name].kind == "arkit" else "sim3")
                          + "-aligned to the estimate, display only" for name in reference_lines},
        fusion=dict(method="sparse TSDF (dtp.fusion.TSDFVolume)", depth="LiDAR", voxel_m=voxel,
                    trunc_m=volume.trunc, median_depth_m=median_depth,
                    voxel_rule=f"{fusion.VOXEL_PER_PIXEL} depth-pixel footprints at the median depth, "
                               f"clipped to {fusion.VOXEL_LIMITS} m",
                    masks=limits, frames_fused=volume.n_integrated, voxels=len(volume),
                    surface_points=int(len(surface[0])), min_weight=2),
        view=dict(up=up_mode, up_vector=up.tolist(), elevation_deg=float(np.rad2deg(view.elevation)),
                  distance_m=view.distance, drift_deg=DRIFT_DEG, swing_deg=SWING_DEG),
        video=dict(size=list(size), fps=out_fps, stride=stride,
                   frames={variant: writers[variant].count for variant in variants},
                   title_seconds=TITLE_SECONDS),
        tracks=track_info, outputs=outputs, seconds=round(time.time() - started, 1))
    (out_dir / f"demo_{segment}.json").write_text(json.dumps(record, indent=2) + "\n")
    print(f"[{segment}] done in {record['seconds']:.0f} s -> {out_dir}")
    return record


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", help="capture name (configs/<capture>.json)")
    parser.add_argument("--segment", nargs="+", default=None, help="segment(s); default: all")
    parser.add_argument("--variants", default="fusion,tracks", help="comma list of: fusion, tracks")
    parser.add_argument("--size", default="1280x720", help="video size WxH (even numbers)")
    parser.add_argument("--stride", type=int, default=None,
                        help="render every n-th frame (default: so that the video has about 15 fps)")
    parser.add_argument("--voxel", type=float, default=None, help="voxel size in metres (default: from the data)")
    parser.add_argument("--up", choices=("gravity", "camera"), default="gravity",
                        help="display 'up': the phone's gravity direction at the first frame, or the "
                             "average top-of-image direction of the estimated cameras")
    parser.add_argument("--max-frames", type=int, default=None, help="only the first n frames (quick look)")
    args = parser.parse_args(argv)

    variants = [v for v in args.variants.split(",") if v]
    if not variants or set(variants) - {"fusion", "tracks"}:
        parser.error("--variants takes fusion and/or tracks")
    size = tuple(int(v) for v in args.size.lower().split("x"))
    capture_cfg = io.load_capture_config(args.capture)
    name = capture_cfg["name"]
    out_dir = io.results_dir(name) / "demo"
    out_dir.mkdir(parents=True, exist_ok=True)
    done = 0
    for segment in args.segment or io.segment_names(capture_cfg):
        try:
            render_segment(name, segment, variants, out_dir, size, args.stride, args.up, args.voxel,
                           args.max_frames)
            done += 1
        except FileNotFoundError as exc:
            print(f"[{segment}] skipped: {exc}")
    return 0 if done else 1


if __name__ == "__main__":
    raise SystemExit(main())
