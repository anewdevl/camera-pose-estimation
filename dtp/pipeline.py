"""The whole pipeline for one segment, driven by one config dict.

    depth + tracks  ->  lift to 3D  ->  filter points  ->  solve pairs  ->  chain  ->  trajectory

``configs/default.json`` is the one default setting. A config has five blocks, and any
subset of keys can be overridden (``load_config`` merges over the default):

    tracks    file name inside ``cache/<capture>/<segment>/`` (or an absolute path)
    depth     source: "lidar", or a model-depth folder inside the segment's cache folder
              such as "depth_promptda" (or an absolute path); sampling: "bilinear" |
              "nearest"; lidar_confidence_with_model_depth: keep using the LiDAR
              confidence map when the depth comes from a model (default false: the
              confidence filter then does nothing)
    filters   see ``dtp.filters.DEFAULT_FILTERS``; ``"capture"`` for depth_max /
              lidar_conf_min means "take the value from configs/<capture>.json"
    solver    keyword arguments of ``dtp.solvers.solve_pair``
    chaining  mode: "keyframe" | "consecutive", kf_step, step

Typical use::

    result = run_segment("cap01_14pro", "easy")                    # default setting
    result = run_segment("cap01_14pro", "easy", {"chaining": {"mode": "consecutive"}})
    metrics = evaluate(result, load_references(result.capture, result.segment))

To change the inputs themselves (another depth map, edited tracks), load once with
``load_segment``, replace fields of the returned ``SegmentData`` and call ``run_on_data``.
"""
from __future__ import annotations

import copy
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import filters, io
from .chaining import chain
from .geometry import Lifted, lift_tracks
from .metrics import evaluate_trajectory, reference_metric_scale
from .tracks import Tracks, load_tracks

DEFAULT_CONFIG_PATH = io.CONFIG_DIR / "default.json"
CONFIG_BLOCKS = ("tracks", "depth", "filters", "solver", "chaining")
PRIMARY_REFERENCE = "pi3x_k"  # the pseudo-GT listed first and used for headline numbers


# ------------------------------------------------------------------ config
def load_config(config: dict | str | Path | None = None) -> dict:
    """The default config with ``config`` (a dict, or a path to a JSON file) merged over it.

    Blocks are merged key by key, so ``{"solver": {"refit": false}}`` changes one value
    and keeps the rest of the default solver settings.
    """
    cfg = json.loads(DEFAULT_CONFIG_PATH.read_text())
    if config is None:
        return cfg
    override = json.loads(Path(config).read_text()) if isinstance(config, (str, Path)) else config
    unknown = set(override) - set(CONFIG_BLOCKS)
    if unknown:
        raise KeyError(f"unknown config blocks {sorted(unknown)}; valid: {CONFIG_BLOCKS}")
    for block, value in override.items():
        if isinstance(cfg[block], dict):
            unknown = set(value) - set(cfg[block])
            if unknown:
                raise KeyError(f"unknown keys {sorted(unknown)} in config block {block!r}")
            cfg[block].update(copy.deepcopy(value))
        else:
            cfg[block] = value
    return cfg


def resolve_config(cfg: dict, capture_cfg: dict) -> dict:
    """Replace the ``"capture"`` placeholders by the values in the capture config."""
    cfg = copy.deepcopy(cfg)
    limits = capture_cfg.get("depth", {})
    if cfg["filters"]["depth_max"] == "capture":
        cfg["filters"]["depth_max"] = float(limits.get("max_depth", filters.DEPTH_MAX))
    if cfg["filters"]["lidar_conf_min"] == "capture":
        cfg["filters"]["lidar_conf_min"] = int(limits.get("min_conf", filters.LIDAR_CONF_MIN))
    return cfg


# ------------------------------------------------------------------ data
@dataclass
class SegmentData:
    """Everything the solver needs for one segment. Fields may be replaced before running."""

    capture: str               # capture name (config file stem)
    segment: str
    capture_cfg: dict
    frame_idx: np.ndarray      # (N,) global frame indices
    timestamps: np.ndarray     # (N,) seconds
    tracks: Tracks
    depth: np.ndarray          # (N,h,w) metres, 0 = invalid; LiDAR or model depth
    K_depth: np.ndarray        # (N,3,3) at the depth resolution
    K_rgb: np.ndarray          # (N,3,3) at the RGB resolution (the tracks' resolution)
    conf: np.ndarray | None    # (N,h',w') confidence map used by the LiDAR-confidence filter
    K_conf: np.ndarray | None  # (N,3,3) at the confidence map's resolution
    T_wc_arkit: np.ndarray     # (N,4,4) the phone's own poses (a reference, not ground truth)
    depth_source: str
    rgb: io.VideoFrames | None = None   # lazy RGB frames at full resolution


def _resolve_path(name: str, capture: str, segment: str) -> Path:
    path = Path(name)
    return path if path.is_absolute() else io.cache_dir(capture, segment) / path


def load_segment(capture: str | Path, segment: str, cfg: dict | None = None) -> SegmentData:
    """Load the raw frames of one segment plus its cached tracks and depth source.

    ``capture`` is a capture name (``configs/<capture>.json``) or a path to such a file;
    ``cfg`` is a pipeline config (only its ``tracks`` and ``depth`` blocks are used here).
    The frames are those the tracks were computed on (``tracks.frame_idx``), which must
    lie inside the segment.
    """
    cfg = load_config(cfg)
    capture_cfg = io.load_capture_config(capture)
    name = capture_cfg["name"]
    segment_range = io.segment_frames(capture_cfg, segment)

    tracks_path = _resolve_path(cfg["tracks"], name, segment)
    if not tracks_path.is_file():
        raise FileNotFoundError(
            f"no tracks for {name}/{segment} at {tracks_path}. Compute them with "
            f"`scripts/track.py {name}` (see notes/data_and_cache.md).")
    tracks = load_tracks(tracks_path)
    frames = tracks.frame_idx
    if frames[0] < segment_range[0] or frames[-1] > segment_range[-1] or np.any(np.diff(frames) <= 0):
        raise ValueError(f"{tracks_path}: frame_idx must increase and stay inside segment "
                         f"{segment!r} ({segment_range[0]}..{segment_range[-1]})")

    cap = io.load_stray(capture_cfg["path"], frames, name=name)
    source = cfg["depth"]["source"]
    if source == "lidar":
        depth, K_depth, conf, K_conf = cap.depth, cap.K_depth, cap.conf, cap.K_depth
    else:
        folder = _resolve_path(source, name, segment)
        if not folder.exists():
            raise FileNotFoundError(
                f"depth source {source!r} not found for {name}/{segment} at {folder}; "
                f"generate it first (scripts/infer_depth.py, notes/data_and_cache.md).")
        depth, K_depth = io.load_model_depth(folder, frames)
        keep = cfg["depth"]["lidar_confidence_with_model_depth"]
        conf, K_conf = (cap.conf, cap.K_depth) if keep else (None, None)
    return SegmentData(capture=name, segment=segment, capture_cfg=capture_cfg, frame_idx=frames,
                       timestamps=cap.timestamps, tracks=tracks, depth=depth, K_depth=K_depth,
                       K_rgb=cap.K_rgb, conf=conf, K_conf=K_conf, T_wc_arkit=cap.T_wc_arkit,
                       depth_source=source, rgb=cap.rgb)


# ------------------------------------------------------------------ run
@dataclass
class Result:
    """Output of one pipeline run on one segment."""

    capture: str
    segment: str
    config: dict               # the resolved config that produced it
    frame_idx: np.ndarray      # (N,) global frame indices
    timestamps: np.ndarray     # (N,) seconds
    T_wc: np.ndarray           # (N,4,4) estimated poses; world = first frame's camera
    info: dict                 # chaining diagnostics, see dtp.chaining.chain
    kept: dict                 # share of observations each filter keeps, see filters.kept_fractions
    lifted: Lifted             # the 3D observations and filter measurements
    valid: np.ndarray          # (N,P) observations that were allowed into the solver


def run_on_data(data: SegmentData, cfg: dict | None = None) -> Result:
    """Lift, filter, solve and chain on already-loaded data (no file access)."""
    cfg = resolve_config(load_config(cfg), data.capture_cfg)
    lifted = lift_tracks(data.tracks, data.depth, data.K_depth, data.K_rgb, data.conf,
                         data.K_conf, sampling=cfg["depth"]["sampling"])
    valid = filters.combine(data.tracks, lifted, cfg["filters"])
    chaining = cfg["chaining"]
    T_wc, info = chain(lifted.X, valid, mode=chaining["mode"], kf_step=chaining["kf_step"],
                       step=chaining["step"], solver=cfg["solver"], timestamps=data.timestamps)
    return Result(capture=data.capture, segment=data.segment, config=cfg,
                  frame_idx=data.frame_idx, timestamps=data.timestamps, T_wc=T_wc, info=info,
                  kept=filters.kept_fractions(data.tracks, lifted, cfg["filters"]),
                  lifted=lifted, valid=valid)


def run_segment(capture: str | Path, segment: str, cfg: dict | None = None) -> Result:
    """Run the pipeline on one segment of a capture with config ``cfg`` (default if None)."""
    cfg = load_config(cfg)
    return run_on_data(load_segment(capture, segment, cfg), cfg)


# ------------------------------------------------------------------ evaluate
def load_references(capture: str | Path, segment: str,
                    data: SegmentData | None = None) -> dict[str, io.Reference]:
    """The reference trajectories available for a segment, keyed by name.

    Pseudo ground truth (``traj_pgt_<name>.npz`` in the segment's cache folder, one per
    3D model; ``PRIMARY_REFERENCE`` first) comes first, then ``"arkit"``, the phone's own visual-inertial odometry
    read straight from the capture. Neither is ground truth. Whatever is missing is
    simply absent from the dict. Pass ``data`` to reuse already-loaded ARKit poses.
    """
    capture_cfg = io.load_capture_config(capture)
    name = capture_cfg["name"]
    found = io.list_pseudo_gt(name, segment)
    order = sorted(found, key=lambda key: (key != PRIMARY_REFERENCE, key))
    refs = {key: io.load_reference(found[key]) for key in order}
    if data is not None:
        frames, T_arkit = data.frame_idx, data.T_wc_arkit
    else:
        frames = io.segment_frames(capture_cfg, segment)
        T_arkit = io.load_stray(capture_cfg["path"], frames, name=name).T_wc_arkit
    refs["arkit"] = io.Reference("arkit", T_arkit, frames, metric=True, kind="arkit")
    return set_metric_scales(refs)


def set_metric_scales(references: dict[str, io.Reference]) -> dict[str, io.Reference]:
    """Fill in ``metric_scale`` of every reference that does not have one yet (in place).

    A metric reference gets factor 1. A non-metric pseudo-GT gets the Sim3 scale that
    maps it onto the ``"arkit"`` entry of the same dict on their common frames
    (``metric_scale_source = "arkit_sim3"``), so that errors measured in its frame can be
    reported in centimetres; the factor depends only on the two references, never on the
    trajectory being scored. Without ARKit (or with fewer than three common frames) the
    factor is 1 and the source ``"none"``: errors then stay in the reference's units.
    """
    arkit = references.get("arkit")
    for ref in references.values():
        if ref.metric_scale is not None:
            continue
        ref.metric_scale, ref.metric_scale_source = 1.0, "metric"
        if not ref.metric:
            factor = None if arkit is None else reference_metric_scale(
                ref.T_wc, ref.frame_idx, arkit.T_wc, arkit.frame_idx)
            ref.metric_scale, ref.metric_scale_source = (1.0, "none") if factor is None \
                else (factor, "arkit_sim3")
    return references


def evaluate(result: Result, references: dict[str, io.Reference]) -> dict:
    """Compare a result with each reference: ``{reference: {alignment: metrics}}``.

    Pseudo-GT references are compared after Sim3 alignment (their scale is arbitrary or
    only approximately metric); ARKit after SE3 and after Sim3. Errors are measured in
    the reference frame and converted to centimetres with the reference's
    ``metric_scale`` (``set_metric_scales`` is applied first: 1 for metric references,
    the reference -> ARKit Sim3 scale for Pi3X / VGGT), see ``evaluate_trajectory``. The metrics of each
    entry are those of ``dtp.metrics.evaluate_trajectory``. A reference sharing fewer
    than two frames with the result is skipped.
    """
    fps = 1.0 / float(np.median(np.diff(result.timestamps)))
    out: dict[str, dict] = {}
    for name, ref in set_metric_scales(references).items():
        modes = ("se3", "sim3") if ref.kind == "arkit" else ("sim3",)
        try:
            out[name] = {mode: evaluate_trajectory(result.T_wc, result.frame_idx, ref.T_wc,
                                                   ref.frame_idx, mode, fps, ref.metric_scale,
                                                   ref.translation_units)
                         for mode in modes}
        except ValueError:
            continue
        out[name]["kind"] = ref.kind
        out[name]["metric_scale_source"] = ref.metric_scale_source
    return out


def save_result(result: Result, metrics: dict | None = None, tag: str = "default") -> Path:
    """Write ``traj_<tag>.npz`` (and ``metrics_<tag>.json``) to ``results/<capture>/<segment>/``.

    The npz holds ``T_wc``, ``frame_idx``, ``timestamps`` and ``info`` (JSON: config,
    per-pair diagnostics, filter statistics). Returns the folder.
    """
    folder = io.results_dir(result.capture, result.segment)
    folder.mkdir(parents=True, exist_ok=True)
    info = dict(config=result.config, kept=result.kept, **result.info)
    np.savez_compressed(folder / f"traj_{tag}.npz", T_wc=result.T_wc, frame_idx=result.frame_idx,
                        timestamps=result.timestamps, info=json.dumps(info, allow_nan=False))
    if metrics is not None:
        summary = dict(capture=result.capture, segment=result.segment, config=result.config,
                       n_frames=int(len(result.frame_idx)),
                       n_failed_pairs=result.info["n_failed_pairs"],
                       median_inliers=result.info["median_inliers"],
                       kept=result.kept, references=metrics)
        (folder / f"metrics_{tag}.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    return folder
