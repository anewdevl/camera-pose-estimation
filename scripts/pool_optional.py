#!/usr/bin/env python
"""Pool the optional-item tables and the default-pipeline evaluation over all captures.

    python scripts/pool_optional.py                 # every capture under results/
    python scripts/pool_optional.py cap01_14pro cap04_tabletop3

Reads only files that the other scripts wrote, runs nothing:

    results/<capture>/optional/{depth,icp,trackers}.csv      (exp_depth / exp_icp / exp_trackers)
    results/<capture>/evaluation/metrics.csv                 (evaluate.py)
    results/<capture>/<segment>/metrics_default.json         (run_pipeline.py)
    results/<capture>/failure_analysis/pairs.csv             (failure_analysis.py; optional)

and writes

    results/_pooled/optional/{depth,icp,trackers}.{csv,md}   per-variant mean / median over the
                                                             segments and wins / losses against the
                                                             default row, per-segment matrices, and
                                                             selected pairs of variants compared
                                                             with each segment's reference noise floor
    results/_pooled/evaluation.{csv,md}                      the default pipeline on every segment

A capture or file that is missing is left out with a message. Pseudo-GT and ARKit are
references, not ground truth; with a handful of segments the tables are per-segment
values and wins / losses, not statistics.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import experiments as ex  # noqa: E402
from dtp import io  # noqa: E402

PGT = "pgt"                # name under which the primary pseudo-GT columns are filed
# stem -> (title, baseline variant, what the baseline is)
OPTIONAL = {
    "depth": ("Depth sources", "lidar", "LiDAR depth"),
    "icp": ("ICP refinement", "default", "the default pipeline without ICP"),
    "trackers": ("Point trackers", "cotracker3", "CoTracker3 online, the pipeline default"),
}
# stem -> pairs (a, b) whose difference a - b in the Sim3 ATE against the primary pseudo-GT is
# compared with the reference noise floor of each segment. For the trackers: every variant
# against the online default, then the three offline trackers against each other.
PAIRS = {
    "depth": [("promptda+lidarconf", "lidar"), ("vda_large_raw", "vda_raw"),
              ("vda_large_clip", "vda_clip"), ("vda_large_frame", "vda_frame")],
    "icp": [("default+icp", "default")],
    "trackers": [("cotracker3_offline", "cotracker3"), ("tapir", "cotracker3"), ("locotrack", "cotracker3"),
                 ("tapir", "cotracker3_offline"), ("locotrack", "cotracker3_offline"), ("locotrack", "tapir")],
}
# stem -> {variant: (label, the variant it is shown next to)}: rows that are not comparable
# with the others (other query points) and are kept out of every pooled table.
APART = {"trackers": {"cotracker3_fromscratch": (
    "cotracker3 online, re-tracked from scratch with scripts/track.py (different query points)",
    "cotracker3")}}
FLOOR_NOTE = (
    "*Reference noise floor* of a segment: the Sim3 ATE between the primary pseudo-GT (Pi3X) and "
    "ARKit on that segment (`results/<capture>/evaluation/metrics.csv`, cross-reference row). The two "
    "references are both meant to be the truth and differ by that much, so a difference between two "
    "variants that is smaller than the floor is not resolved by this reference; one that is larger "
    "is resolved, which says nothing about its cause. The floor applies "
    "to the ATE against Pi3X only (method of `notes/verification.md`, 6c).")
# optional-CSV column -> (reference, metric) in the naming of dtp.experiments
POSE_COLUMNS = {
    "ate_pgt_cm": (PGT, "ate_sim3_cm"), "rpe_step_cm": (PGT, "rpe_step_cm"),
    "rpe_step_deg": (PGT, "rpe_step_deg"), "rpe_1s_cm": (PGT, "rpe_1s_cm"),
    "rpe_1s_deg": (PGT, "rpe_1s_deg"), "ate_arkit_se3_cm": ("arkit", "ate_se3_cm"),
    "ate_arkit_sim3_cm": ("arkit", "ate_sim3_cm"), "scale_arkit": ("arkit", "sim3_scale"),
    "failed_pairs": ("run", "failed_pairs"),
}
MEASURES = [("ATE vs primary pseudo-GT, Sim3 (cm)", PGT, "ate_sim3_cm"),
            ("ATE vs ARKit, SE3 (cm)", "arkit", "ate_se3_cm"),
            ("RPE step vs pseudo-GT (cm)", PGT, "rpe_step_cm"),
            ("RPE step vs pseudo-GT (deg)", PGT, "rpe_step_deg")]
MATRICES = [("ATE vs the primary pseudo-GT (Pi3X), Sim3, cm", PGT, "ate_sim3_cm", 2, True),
            ("ATE vs ARKit, SE3, cm (a wrong trajectory size counts)", "arkit", "ate_se3_cm", 2, True),
            ("ATE vs ARKit, Sim3, cm (size fitted away)", "arkit", "ate_sim3_cm", 2, True),
            ("RPE over one pseudo-GT step, translation, cm", PGT, "rpe_step_cm", 2, True),
            ("RPE over one pseudo-GT step, rotation, deg", PGT, "rpe_step_deg", 3, True),
            ("Sim3 scale, trajectory -> ARKit (a size ratio only when the two paths have the same shape)",
             "arkit", "sim3_scale", 3, False),
            ("Failed pairs", "run", "failed_pairs", 1, False)]
NOTE = ("**The references are not ground truth.** The pseudo-GT is the Pi3X model's poses on sampled "
        "frames (compared after Sim3 alignment; its unit comes from ARKit); ARKit is the phone's own "
        "visual-inertial odometry. Lower is better. With this few segments read the per-segment "
        "values and the wins / losses; no significance is claimed.")


def _number(text: str) -> float | None:
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if np.isfinite(value) else None


def read_csv(path: Path) -> list[dict]:
    with path.open(newline="") as handle:
        return list(csv.DictReader(handle))


def captures_present(results_root: Path, wanted: list[str] | None = None) -> list[str]:
    """List capture folders, excluding figures and underscore-prefixed folders."""
    names = sorted(p.name for p in results_root.iterdir() if p.is_dir() and p.name != "figures" and not p.name.startswith("_"))
    return [n for n in names if not wanted or n in wanted]


def load_optional(results_root: Path, captures: list[str], stem: str,
                  log=print) -> tuple[list[dict], list[dict]]:
    """(raw rows with a ``capture`` column, the same rows in ``dtp.experiments`` naming)."""
    raw, tidy = [], []
    for capture in captures:
        path = results_root / capture / "optional" / f"{stem}.csv"
        if not path.exists():
            log(f"[{stem}] {capture}: no {path.name}, left out")
            continue
        for row in read_csv(path):
            raw.append({"capture": capture, **row})
            entry = dict(capture=capture, segment=row["segment"], variant=row["variant"],
                         label=row["variant"], primary_ref=PGT if _number(row.get("ate_pgt_cm")) is not None else "")
            for column, (reference, name) in POSE_COLUMNS.items():
                entry[f"{reference}__{name}"] = _number(row.get(column))
            tidy.append(entry)
    return raw, tidy


def _float_cells(rows: list[dict]) -> list[dict]:
    """``matrix_table`` formats floats only; whole numbers such as failed pairs stay ints."""
    out = []
    for row in rows:
        row = dict(row)
        value = row.get("run__failed_pairs")
        if value is not None:
            row["run__failed_pairs"] = int(value)
        out.append(row)
    return out


def optional_report(stem: str, tidy: list[dict], floors: dict | None = None) -> str:
    """Markdown for one optional item: pooled table, one matrix per measure, the pairs of
    ``PAIRS`` against the noise floor (``floors``: (capture, segment) -> cm), and the
    variants of ``APART`` in a section of their own."""
    title, baseline, baseline_text = OPTIONAL[stem]
    floors = floors or {}
    every_row, tidy = tidy, [row for row in tidy if row["variant"] not in APART.get(stem, {})]
    variants = [ex.Variant(name, name, {}) for name in dict.fromkeys(row["variant"] for row in tidy)]
    names = ", ".join(dict.fromkeys(row["capture"] for row in tidy))
    lines = [f"# {title}: pooled over {names}", "",
             f"Written by `scripts/pool_optional.py` from `results/<capture>/optional/{stem}.csv`; "
             f"the per-capture `{stem}.md` files explain the variants.", "", NOTE, "",
             f"Pooled over {len(ex.segment_keys(tidy))} segments. `n` is the number of segments that have "
             f"the variant and the reference; W/L/T counts segments where the variant is better / worse / "
             f"tied with `{baseline}` ({baseline_text}). Ties are decided after rounding both values to two "
             f"decimals, also for degree columns, which are printed with three. Means are over the segments a variant "
             f"has, so compare means only between variants with the same `n`.", "",
             ex.pooled_table(tidy, variants, baseline, MEASURES), ""]
    rows = _float_cells(tidy)
    for heading, reference, name, digits, compare in MATRICES:
        if all(ex.metric(row, reference, name) is None for row in rows):
            continue
        lines += [f"## {heading}", "",
                  ex.matrix_table(rows, variants, reference, name, baseline if compare else None, digits), ""]
    lines += [floor_section(tidy, PAIRS.get(stem, []), floors), apart_section(stem, every_row, floors)]
    return "\n".join(lines).rstrip() + "\n"


def floor_section(tidy: list[dict], pairs: list[tuple[str, str]], floors: dict) -> str:
    """Markdown: for each pair (a, b) the per-segment difference a - b in the Sim3 ATE against
    the primary pseudo-GT, next to the segment's reference noise floor, and whether it exceeds it.

    ``floors`` maps (capture, segment) to the floor in cm. Pairs with no common segment are
    left out; the result is empty when nothing can be compared.
    """
    table, keys = {(r["capture"], r["segment"], r["variant"]): r for r in tidy}, ex.segment_keys(tidy)
    measures = [(PGT, "ate_sim3_cm"), ("arkit", "ate_se3_cm"), (PGT, "rpe_step_cm"), (PGT, "rpe_step_deg")]
    detail, counts = [], []
    for a, b in pairs:
        cells, better, worse, within, compared = [f"`{a}` minus `{b}`"], 0, 0, 0, 0
        for key in keys:
            ra, rb = table.get((*key, a)), table.get((*key, b))
            va = ex.metric(ra, PGT, "ate_sim3_cm") if ra else None
            vb = ex.metric(rb, PGT, "ate_sim3_cm") if rb else None
            floor = floors.get(key)
            if va is None or vb is None:
                cells.append("-")
                continue
            compared += 1
            diff = va - vb
            if floor is None:
                cells.append(f"{diff:+.2f} (no floor)")
            elif abs(diff) > floor:
                better, worse = better + (diff < 0), worse + (diff > 0)
                cells.append(f"**{diff:+.2f}** (floor {floor:.2f}: **yes**)")
            else:
                within += 1
                cells.append(f"{diff:+.2f} (floor {floor:.2f}: no)")
        if not compared:
            continue
        detail.append(cells + [f"{better} / {worse} / {within}"])
        counts.append([f"`{a}` vs `{b}`", str(compared), f"{better} / {worse} / {within}"] +
                      ["/".join(map(str, ex.wins_losses(tidy, a, b, reference, name)))
                       for reference, name in measures])
    if not detail:
        return ""
    several = len({capture for capture, _ in keys}) > 1
    header = ["difference"] + [f"{c}/{s}" if several else s for c, s in keys] + \
             ["above the floor: lower / higher; within the floor"]
    return "\n".join([
        "## Differences against the reference noise floor", "", FLOOR_NOTE, "",
        "Each cell: difference in ATE vs Pi3X (Sim3, cm; negative = the first variant is lower), "
        "the segment's floor, and whether the difference exceeds it.", "",
        ex.markdown_table(header, detail), "",
        "The same pairs as counts. W/L/T = segments where the first variant is lower / higher / tied "
        "(ties are decided after rounding both values to two decimals, also for degree columns, which are "
        "printed with three); only the first column is tested against the floor, and the ARKit SE3 column also "
        "counts the size of the path.", "",
        ex.markdown_table(["pair", "segments", "ATE vs Pi3X above the floor: lower / higher; within",
                           "ATE vs Pi3X: W/L/T", "ATE vs ARKit SE3: W/L/T", "RPE step cm: W/L/T",
                           "RPE step deg: W/L/T"], counts), ""])


def apart_section(stem: str, tidy: list[dict], floors: dict) -> str:
    """Markdown for the variants of ``APART``: each next to its comparison row, per segment."""
    table = {(r["capture"], r["segment"], r["variant"]): r for r in tidy}
    lines = []
    for variant, (label, beside) in APART.get(stem, {}).items():
        body = []
        for row in (r for r in tidy if r["variant"] == variant):
            key = (row["capture"], row["segment"])
            for name, r in ((f"`{beside}` (cached)", table.get((*key, beside))), (label, row)):
                if r is None:
                    continue
                body.append([f"{key[0]}/{key[1]}", name, _cell(ex.metric(r, PGT, "ate_sim3_cm")),
                             _cell(ex.metric(r, PGT, "rpe_step_cm")), _cell(ex.metric(r, PGT, "rpe_step_deg"), 3),
                             _cell(ex.metric(r, "arkit", "ate_se3_cm")), _cell(ex.metric(r, "arkit", "ate_sim3_cm")),
                             _cell(ex.metric(r, "arkit", "sim3_scale"), 3), _cell(r.get("run__failed_pairs"), 0),
                             _cell(floors.get(key))])
        if body:
            lines += [f"## Reported apart: {label}", "",
                      "Not the same query points as the rows above, so it is in none of the pooled "
                      "tables or counts. The last column is the segment's reference noise floor for "
                      "the ATE vs Pi3X.", "",
                      ex.markdown_table(["segment", "tracks", "ATE vs Pi3X, Sim3 (cm)", "RPE step (cm)",
                                         "RPE step (deg)", "ATE vs ARKit, SE3 (cm)", "ATE vs ARKit, Sim3 (cm)",
                                         "scale -> ARKit", "failed pairs", "floor (cm)"], body)
                      .replace("|---|---:|", "|---|---|", 1), ""]
    return "\n".join(lines)


def write_rows(path: Path, rows: list[dict]) -> None:
    keys: list[str] = []
    for row in rows:
        keys += [k for k in row if k not in keys]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=keys, restval="")
        writer.writeheader()
        writer.writerows(rows)


# ------------------------------------------------------------------ default-pipeline evaluation
def evaluation_rows(results_root: Path, captures: list[str], log=print) -> list[dict]:
    """One row per segment for the default pipeline, from evaluate.py's ``metrics.csv``,
    run_pipeline.py's ``metrics_default.json`` and (when present) failure_analysis.py's ``pairs.csv``."""
    out = []
    for capture in captures:
        path = results_root / capture / "evaluation" / "metrics.csv"
        if not path.exists():
            log(f"[evaluation] {capture}: no evaluation/metrics.csv, left out")
            continue
        metrics = read_csv(path)
        pairs_path = results_root / capture / "failure_analysis" / "pairs.csv"
        pairs = read_csv(pairs_path) if pairs_path.exists() else []
        for segment in dict.fromkeys(row["segment"] for row in metrics):
            rows = [r for r in metrics if r["segment"] == segment]
            find = lambda kind, a, b, alignment: next(                       # noqa: E731
                (r for r in rows if (r["kind"], r["a"], r["b"], r["alignment"]) == (kind, a, b, alignment)), {})
            head = next((r for r in rows if r["kind"] == "estimate" and r["headline"] == "1"), {})
            reference = head.get("b", "")
            is_pgt = reference not in ("", "arkit")
            floor = find("cross_reference", reference, "arkit", "sim3") if is_pgt else {}
            se3, sim3 = find("estimate", "ours", "arkit", "se3"), find("estimate", "ours", "arkit", "sim3")
            entry = dict(capture=capture, segment=segment, headline_reference=reference,
                         frames=_number(se3.get("n_frames")), reference_frames=_number(head.get("n_frames")))
            for key in ("ate_cm", "rpe_step_cm", "rpe_step_deg", "rpe_1s_cm", "rpe_1s_deg"):
                entry[f"pgt_{key}"] = _number(head.get(key)) if is_pgt else None
                entry[f"floor_{key}"] = _number(floor.get(key))
            entry.update(arkit_se3_ate_cm=_number(se3.get("ate_cm")), arkit_sim3_ate_cm=_number(sim3.get("ate_cm")),
                         arkit_sim3_scale=_number(sim3.get("scale")), failed_pairs=None, median_inliers=None,
                         kept_pct=None, arkit_path_length_m=None, median_depth_used_points_m=None)
            json_path = results_root / capture / segment / "metrics_default.json"
            if json_path.exists():
                run = json.loads(json_path.read_text())
                entry.update(failed_pairs=run.get("n_failed_pairs"), median_inliers=run.get("median_inliers"),
                             kept_pct=100.0 * run["kept"]["combined"] if "kept" in run else None)
                drift = run.get("references", {}).get("arkit", {}).get("se3", {}).get("drift") or {}
                entry["arkit_path_length_m"] = drift.get("path_length_m")
            depths = [_number(r.get("depth_median_m")) for r in pairs if r["segment"] == segment]
            depths = [d for d in depths if d is not None]
            if depths:
                entry["median_depth_used_points_m"] = float(np.median(depths))
            out.append(entry)
    return out


def _cell(value, digits: int = 2) -> str:
    if value is None:
        return "-"
    return f"{value:.{digits}f}" if digits else str(int(round(value)))


def evaluation_report(rows: list[dict]) -> str:
    body = []
    for r in rows:
        ratio = (r["pgt_ate_cm"] / r["floor_ate_cm"]) if r["pgt_ate_cm"] and r["floor_ate_cm"] else None
        body.append([f"{r['capture']}/{r['segment']}", _cell(r["frames"], 0),
                     _cell(r["arkit_path_length_m"]), _cell(r["median_depth_used_points_m"]),
                     r["headline_reference"] or "-", _cell(r["pgt_ate_cm"]),
                     f"{_cell(r['pgt_rpe_step_cm'])} / {_cell(r['pgt_rpe_step_deg'], 3)}",
                     f"{_cell(r['pgt_rpe_1s_cm'])} / {_cell(r['pgt_rpe_1s_deg'], 3)}",
                     _cell(r["floor_ate_cm"]), _cell(ratio, 1), _cell(r["arkit_se3_ate_cm"]),
                     _cell(r["arkit_sim3_ate_cm"]), _cell(r["arkit_sim3_scale"], 3),
                     _cell(r["failed_pairs"], 0), _cell(r["median_inliers"], 0), _cell(r["kept_pct"], 1)])
    header = ["segment", "frames", "path length, ARKit (m)", "median depth of used points (m)",
              "headline reference", "ATE Sim3 (cm)", "RPE step (cm / deg)", "RPE 1 s (cm / deg)",
              "floor: reference vs ARKit, ATE (cm)", "ATE / floor", "ATE vs ARKit SE3 (cm)",
              "ATE vs ARKit Sim3 (cm)", "scale, ours -> ARKit", "failed pairs", "median inliers",
              "observations kept (%)"]
    names = ", ".join(dict.fromkeys(r["capture"] for r in rows))
    lines = [f"# The default pipeline on every segment: {names}", "",
             "Written by `scripts/pool_optional.py` from `results/<capture>/evaluation/metrics.csv`, "
             "`results/<capture>/<segment>/metrics_default.json` and "
             "`results/<capture>/failure_analysis/pairs.csv`. One row per segment; nothing is averaged.",
             "", NOTE, "",
             "- *headline reference*: Pi3X (`pi3x_k`) when present, else the first pseudo-GT; `-` = none.",
             "- *floor*: the same Sim3 ATE between the headline reference and ARKit. Two references that "
             "are both meant to be the truth differ by that much, so an error of ours below it cannot be "
             "resolved.",
             "- *scale, ours -> ARKit*: the Sim3 scale that maps our trajectory onto ARKit's. It is a size "
             "ratio only when the two paths have the same shape (cap01 hard: 1.080, our path is about 7 % "
             "short). On cap02 and cap03 it is not: `notes/verification.md` (6a) measures step lengths "
             "within 2 % of ARKit's and too little rotation, which bends the orbit into a wider arc that "
             "the Sim3 fit then shrinks.",
             "- *path length*: length of the ARKit path over the segment. *Median depth of used points*: "
             "median over the solved pairs of the median depth of the points shared by the pair.",
             "- *RPE step* is over one pseudo-GT sample (about 10 frames), *RPE 1 s* over about one second.",
             "", ex.markdown_table(header, body), ""]
    return "\n".join(lines).rstrip() + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("captures", nargs="*", help="capture names (default: every capture under results/)")
    args = parser.parse_args(argv)
    results_root = io.results_dir(ex.POOLED).parent
    captures = captures_present(results_root, args.captures)
    if not captures:
        print("nothing to pool: no capture folders under results/")
        return 0
    pooled = results_root / ex.POOLED
    rows = evaluation_rows(results_root, captures)
    floors = {(r["capture"], r["segment"]): r["floor_ate_cm"] for r in rows if r["floor_ate_cm"] is not None}
    for stem in OPTIONAL:
        raw, tidy = load_optional(results_root, captures, stem)
        if not tidy:
            print(f"[{stem}] no rows, nothing written")
            continue
        folder = pooled / "optional"
        write_rows(folder / f"{stem}.csv", raw)
        (folder / f"{stem}.md").write_text(optional_report(stem, tidy, floors))
        print(f"wrote {folder / stem}.csv/.md")
    if rows:
        write_rows(pooled / "evaluation.csv", rows)
        (pooled / "evaluation.md").write_text(evaluation_report(rows))
        print(f"wrote {pooled / 'evaluation'}.csv/.md")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
