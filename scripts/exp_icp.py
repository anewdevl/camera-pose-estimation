#!/usr/bin/env python
"""Optional item: ICP refinement of the solved poses, as an extra step after the first solve.

    python scripts/exp_icp.py cap01_14pro [--segments easy hard]

Two variants per segment, declared before any result was seen:

    default        the default pipeline (configs/default.json)
    default+icp    the same trajectory, each solved pair refined by guarded point-to-plane
                   ICP on the LiDAR depth maps (dtp.icp, default parameters), chained the
                   same way

Writes ``results/<capture>/optional/icp.csv``, ``icp.md``, ``icp.png`` and
``icp_pairs.csv`` (one row per refined pair). A segment without tracks is skipped.
"""
from __future__ import annotations

import dataclasses
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

import optional_common as oc  # noqa: E402
from dtp import icp, io  # noqa: E402
from dtp.pipeline import load_references, load_segment, run_on_data  # noqa: E402

PAIR_KEYS = ("a", "b", "accepted", "reason", "overlap0", "overlap1", "rmse0", "rmse1", "dt_m",
             "dr_deg", "iterations", "converged", "solver_failed")


def run_segment(capture: str, segment: str) -> tuple[list[dict], list[dict]]:
    data = load_segment(capture, segment)
    if data.depth_source != "lidar":
        raise SystemExit("exp_icp.py refines on the LiDAR depth; the default depth source must be lidar")
    refs = load_references(capture, segment, data)
    start = time.perf_counter()
    result = run_on_data(data)
    solve_s = time.perf_counter() - start
    T_icp, info = icp.refine_trajectory(data.depth, data.K_depth, data.conf, result.T_wc,
                                        result.info["pairs"], data.timestamps)
    refined = dataclasses.replace(result, T_wc=T_icp)
    change_t, change_r = zip(*(icp.pose_change(a, b) for a, b in zip(result.T_wc, T_icp)))
    rows = [dict(segment=segment, variant="default", **oc.pose_columns(result, refs),
                 runtime_s=solve_s),
            dict(segment=segment, variant="default+icp", **oc.pose_columns(refined, refs),
                 runtime_s=solve_s + info["runtime_s"], icp_runtime_s=info["runtime_s"],
                 pairs=info["n_pairs"], accepted=info["n_accepted"],
                 accepted_pct=100.0 * info["accept_rate"],
                 rejected=", ".join(f"{k} {v}" for k, v in sorted(info["reject_reasons"].items())) or "none",
                 median_dt_mm=info["median_dt_mm"], max_dt_mm=info["max_dt_mm"],
                 median_dr_deg=info["median_dr_deg"], max_dr_deg=info["max_dr_deg"],
                 median_overlap=float(np.median([p["overlap1"] for p in info["pairs"] if "overlap1" in p])),
                 median_rmse0_mm=_median_mm(info["pairs"], "rmse0"),
                 median_rmse1_mm=_median_mm(info["pairs"], "rmse1"),
                 max_pose_shift_cm=100.0 * max(change_t), max_pose_turn_deg=max(change_r))]
    pair_rows = [dict(segment=segment, **{k: p.get(k) for k in PAIR_KEYS}) for p in info["pairs"]]
    return rows, pair_rows


def _median_mm(pairs: list[dict], key: str) -> float | None:
    values = [p[key] for p in pairs if p.get(key) is not None]
    return float(1000.0 * np.median(values)) if values else None


def write_markdown(capture: str, rows: list[dict], path: Path) -> None:
    pose = oc.md_table(rows, [
        ("segment", "segment", 0), ("variant", "variant", 0), ("ate_pgt_cm", "ATE pgt Sim3 cm", 2),
        ("rpe_step_cm", "RPE step cm", 2), ("rpe_step_deg", "RPE step deg", 3),
        ("rpe_1s_cm", "RPE 1 s cm", 2), ("rpe_1s_deg", "RPE 1 s deg", 3),
        ("ate_arkit_se3_cm", "ATE ARKit SE3 cm", 2), ("ate_arkit_sim3_cm", "ATE ARKit Sim3 cm", 2),
        ("runtime_s", "runtime s", 1)])
    what = oc.md_table([r for r in rows if r["variant"] == "default+icp"], [
        ("segment", "segment", 0), ("variant", "variant", 0), ("pairs", "pairs", 0),
        ("accepted_pct", "ICP accepted %", 1), ("rejected", "rejected (reason count)", 0),
        ("median_dt_mm", "median change mm", 2), ("max_dt_mm", "max change mm", 1),
        ("median_dr_deg", "median change deg", 3), ("max_dr_deg", "max change deg", 2),
        ("median_overlap", "median overlap", 2), ("median_rmse0_mm", "plane RMSE before mm", 2),
        ("median_rmse1_mm", "plane RMSE after mm", 2), ("max_pose_shift_cm", "largest pose shift cm", 1),
        ("icp_runtime_s", "ICP s", 1)])
    wins = oc.wins_table(rows, "default", [
        ("ate_pgt_cm", "ATE pgt"), ("rpe_step_cm", "RPE step cm"), ("rpe_step_deg", "RPE step deg"),
        ("ate_arkit_se3_cm", "ATE ARKit SE3")])
    params, guard = icp.ICPParams(), icp.ICPGuard()
    path.write_text(f"""# {capture}: ICP refinement of the solved poses

Written by `scripts/exp_icp.py`. `default` is the default pipeline; `default+icp` refines
each solved pair `(a, b)` with guarded point-to-plane ICP between the two LiDAR depth maps,
starting from the solved relative pose, and chains the pairs the same way.

{oc.REFERENCE_NOTE}

Declared before any result: ICP parameters `{dataclasses.asdict(params)}`; guard
`{dataclasses.asdict(guard)}` (a refinement that fails any check is discarded and the solved
pose is kept).

## Pose accuracy

{pose}

## Wins / losses against `default` (lower is a win)

{wins}

## What ICP did

"change" is how far ICP moved the relative pose of a pair (accepted pairs only);
"largest pose shift" is the biggest difference between the two trajectories at any frame;
"plane RMSE" is the point-to-plane distance over the matched points before and after.

{what}
""")


def main(argv: list[str] | None = None) -> int:
    args = oc.parser(__doc__).parse_args(argv)
    cfg = io.load_capture_config(args.capture)
    rows, pair_rows = [], []
    for segment in oc.segments_of(cfg, args.segments):
        try:
            seg_rows, seg_pairs = run_segment(cfg["name"], segment)
        except FileNotFoundError as exc:
            print(f"[{segment}] skipped: {exc}")
            continue
        rows += seg_rows
        pair_rows += seg_pairs
        r = seg_rows[1]
        print(f"[{segment}] ATE pgt {oc.fmt(seg_rows[0]['ate_pgt_cm'])} -> {oc.fmt(r['ate_pgt_cm'])} cm, "
              f"ICP accepted {r['accepted']}/{r['pairs']}, {r['icp_runtime_s']:.1f} s")
    if not rows:
        print("nothing to report")
        return 1
    folder = oc.out_dir(cfg["name"])
    oc.write_csv(rows, folder / "icp.csv")
    oc.write_csv(pair_rows, folder / "icp_pairs.csv")
    write_markdown(cfg["name"], rows, folder / "icp.md")
    oc.bar_figure(rows, [("ate_pgt_cm", "ATE vs Pi3X pseudo-GT, Sim3 (cm)"),
                         ("rpe_step_cm", "RPE step vs Pi3X (cm)"),
                         ("ate_arkit_se3_cm", "ATE vs ARKit, SE3 (cm)")],
                  folder / "icp.png", f"{cfg['name']}: ICP refinement (references are not ground truth)")
    print(f"wrote {folder / 'icp.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
