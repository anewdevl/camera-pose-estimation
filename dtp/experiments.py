"""Sweep helper for the design-question experiments (points, solvers, chaining).

An experiment is a list of named ``Variant`` objects, each one a config override over
``configs/default.json``. The data of a segment is loaded once and every variant is run
on it with ``pipeline.run_on_data``; each run is compared with every reference that is
available (pseudo ground truth from 3D models, and the phone's ARKit odometry; neither
is ground truth) and flattened into one "tidy" row: a plain dict with one value per key.

    for data, references in iter_segments(["cap01_14pro"]):
        rows, trajectories = run_variants(data, references, VARIANTS)

Row keys: ``capture, segment, variant, label, group``, run statistics (``kept_pct``,
``n_failed_pairs``, ``median_inlier_ratio`` ...), ``primary_ref`` (the pseudo-GT used for
headline numbers, or "" when the segment has none) and, per reference ``<ref>``,
``<ref>__ate_sim3_cm``, ``<ref>__rpe_step_cm`` ... (see ``REF_METRICS``). ARKit also has
``arkit__ate_se3_cm``, and its RPE and drift come from the SE3 alignment because ARKit
is metric. ``<ref>__sim3_scale`` is the fitted Sim3 scale, trajectory -> reference
(``arkit__sim3_scale`` far from 1 = the run's trajectory has the wrong size, which Sim3
forgives and SE3 does not). ``<ref>__metric_scale`` is the factor that turned errors
measured in that reference's frame into centimetres; it is the same for every variant
(see ``dtp.metrics.evaluate_trajectory``). A metric that cannot be computed is None.

The rest of the module turns rows into CSV / Markdown tables and holds the few plotting
conventions the three experiment scripts share.
"""
from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterator, Sequence

import numpy as np

from . import io, metrics
from .pipeline import (PRIMARY_REFERENCE, Result, SegmentData, evaluate, load_config,
                       load_references, load_segment, run_on_data)

#: Per-reference metrics stored in a row as ``<ref>__<name>``.
REF_METRICS = ("ate_sim3_cm", "rpe_step_cm", "rpe_step_deg", "rpe_1s_cm", "rpe_1s_deg",
               "drift_pct", "drift_final_cm", "drift_final_deg")
RUN_KEYS = ("capture", "segment", "variant", "label", "group", "n_frames", "n_pairs",
            "n_failed_pairs", "failed_frames", "kept_pct", "median_points", "median_inliers",
            "median_inlier_ratio", "median_residual_mm", "primary_ref")
POOLED = "_pooled"
#: Segment colours (fixed order) and variant colours used by the figures.
COLOURS = ("#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948")
INK, MUTED, GRID = "#2b2b29", "#6b6a63", "#e4e3dc"


@dataclass(frozen=True)
class Variant:
    """One named pipeline setting: ``override`` is merged over the default config."""

    name: str            # short id used in files, e.g. "F4_edge_guard"
    label: str           # what a reader sees in tables and figures
    override: dict       # config override, same structure as configs/default.json
    group: str = ""      # free tag, e.g. "ladder" / "leave_one_out"


def merge_overrides(*overrides: dict) -> dict:
    """Merge config overrides block by block; later ones win key by key."""
    out: dict = {}
    for override in overrides:
        for block, value in override.items():
            if isinstance(value, dict):
                out[block] = {**out.get(block, {}), **value}
            else:
                out[block] = value
    return out


# ------------------------------------------------------------------ running
def primary_reference(metrics_by_ref: dict) -> str:
    """Name of the pseudo-GT used for headline numbers ("" when there is none)."""
    names = [name for name, entry in metrics_by_ref.items() if entry["kind"] == "pseudo_gt"]
    if PRIMARY_REFERENCE in names:
        return PRIMARY_REFERENCE
    return names[0] if names else ""


def _reference_columns(name: str, entry: dict) -> dict:
    """Flatten the metrics of one reference. ARKit: RPE and drift from the SE3 alignment."""
    detail = entry["se3"] if "se3" in entry else entry["sim3"]
    step, second = detail["rpe_step"] or {}, detail["rpe_1s"] or {}
    out = {f"{name}__sim3_scale": entry["sim3"]["scale"],
           f"{name}__metric_scale": entry["sim3"]["metric_scale"],
           f"{name}__ate_sim3_cm": entry["sim3"]["ate_rmse_cm"],
           f"{name}__rpe_step_cm": step.get("trans_rmse_cm"),
           f"{name}__rpe_step_deg": step.get("rot_rmse_deg"),
           f"{name}__rpe_1s_cm": second.get("trans_rmse_cm"),
           f"{name}__rpe_1s_deg": second.get("rot_rmse_deg"),
           f"{name}__drift_pct": detail["drift"]["final_trans_pct"],
           f"{name}__drift_final_cm": detail["drift"]["final_trans_cm"],
           f"{name}__drift_final_deg": detail["drift"]["final_rot_deg"]}
    if "se3" in entry:
        out[f"{name}__ate_se3_cm"] = entry["se3"]["ate_rmse_cm"]
    return out


def tidy_row(result: Result, metrics_by_ref: dict, variant: Variant) -> dict:
    """One flat row for one (segment, variant) run; see the module docstring."""
    pairs = result.info["pairs"]
    solved = [p for p in pairs if not p["failed"]]

    def median(key: str, scale: float = 1.0) -> float | None:
        return scale * float(np.median([p[key] for p in solved])) if solved else None

    row = dict(capture=result.capture, segment=result.segment, variant=variant.name,
               label=variant.label, group=variant.group, n_frames=int(len(result.frame_idx)),
               n_pairs=len(pairs), n_failed_pairs=int(result.info["n_failed_pairs"]),
               failed_frames=" ".join(str(int(result.frame_idx[b])) for b in result.info["failed_frames"]),
               kept_pct=100.0 * result.kept["combined"],
               median_points=float(np.median([p["n_points"] for p in pairs])) if pairs else None,
               median_inliers=median("inlier_count"), median_inlier_ratio=median("inlier_ratio"),
               median_residual_mm=median("residual_median", 1000.0),
               primary_ref=primary_reference(metrics_by_ref))
    for name, entry in metrics_by_ref.items():
        row.update(_reference_columns(name, entry))
    return row


def run_variants(data: SegmentData, references: dict[str, io.Reference],
                 variants: Sequence[Variant], base: dict | None = None,
                 log: Callable[[str], None] | None = None
                 ) -> tuple[list[dict], dict[str, np.ndarray]]:
    """Run every variant on one loaded segment.

    ``base`` is an optional override applied under every variant. Returns the tidy rows
    and ``{variant name: T_wc (N,4,4)}``.
    """
    names = [v.name for v in variants]
    if len(set(names)) != len(names):
        raise ValueError("variant names must be unique")
    rows, trajectories = [], {}
    for variant in variants:
        cfg = load_config(merge_overrides(base or {}, variant.override))
        result = run_on_data(data, cfg)
        row = tidy_row(result, evaluate(result, references), variant)
        rows.append(row)
        trajectories[variant.name] = result.T_wc
        if log:
            headline = metric(row, "primary", "ate_sim3_cm")
            shown = (f"ATE vs {row['primary_ref']} (Sim3) {headline:.2f} cm" if headline is not None
                     else f"ATE vs arkit (SE3) {_text(row.get('arkit__ate_se3_cm'))} cm")
            log(f"[{data.capture}/{data.segment}] {variant.name}: {shown}, "
                f"{row['n_failed_pairs']} failed pairs, kept {row['kept_pct']:.1f} %")
    return rows, trajectories


def iter_segments(captures: Sequence[str], segment: str | None = None, base: dict | None = None,
                  log: Callable[[str], None] | None = print
                  ) -> Iterator[tuple[SegmentData, dict[str, io.Reference]]]:
    """Yield ``(data, references)`` for each segment of each capture, loading each once.

    A segment whose tracks or depth are missing is skipped with a message; a segment
    without pseudo-GT is evaluated against ARKit only, also with a message.
    """
    for capture in captures:
        capture_cfg = io.load_capture_config(capture)
        name = capture_cfg["name"]
        for seg in [segment] if segment else io.segment_names(capture_cfg):
            try:
                data = load_segment(name, seg, base)
            except FileNotFoundError as exc:
                if log:
                    log(f"[{name}/{seg}] skipped: {exc}")
                continue
            references = load_references(name, seg, data)
            if log and not any(ref.kind == "pseudo_gt" for ref in references.values()):
                log(f"[{name}/{seg}] no pseudo-GT in the cache: evaluating against ARKit only")
            yield data, references


def drift_curve(T_wc: np.ndarray, frame_idx: np.ndarray, timestamps: np.ndarray,
                reference: io.Reference) -> dict:
    """Error growth of one trajectory against one reference, as curves over time.

    Same protocol as the ``drift`` entry of ``metrics.evaluate_trajectory``: align on the
    frames of the first second only; scale 1 for ARKit (metric), the whole-trajectory
    Sim3 scale for a pseudo-GT. Returns ``time_s`` (from the segment start),
    ``trans_err_cm`` (reference-frame error times the reference's ``metric_scale``)
    and ``rot_err_deg`` at the frames shared with the reference.
    """
    i_est, i_ref = metrics.match_frames(frame_idx, reference.frame_idx)
    est, ref = np.asarray(T_wc)[i_est], reference.T_wc[i_ref]
    frames = np.asarray(frame_idx)[i_est]
    fps = 1.0 / float(np.median(np.diff(timestamps)))
    scale = 1.0 if reference.kind == "arkit" else metrics.align(est, ref, "sim3")[1]
    prefix = int(max(2, np.sum(frames - frames[0] <= fps)))
    curves = metrics.drift(est, ref, prefix, scale, reference.metric_scale or 1.0)
    time_s = np.asarray(timestamps)[i_est] - float(timestamps[0])
    return dict(time_s=time_s, trans_err_cm=curves["trans_err_cm"], rot_err_deg=curves["rot_err_deg"])


# ------------------------------------------------------------------ reading rows
def metric(row: dict, reference: str, name: str) -> float | None:
    """``row["<reference>__<name>"]``; ``reference="primary"`` means the row's primary pseudo-GT."""
    ref = row.get("primary_ref", "") if reference == "primary" else reference
    return row.get(f"{ref}__{name}") if ref else None


def reference_names(rows: Sequence[dict]) -> list[str]:
    """References that appear in the rows: primary pseudo-GT first, ARKit last."""
    names = {key.split("__")[0] for row in rows for key in row if "__" in key}
    return sorted(names, key=lambda n: (n == "arkit", n != PRIMARY_REFERENCE, n))


def segment_keys(rows: Sequence[dict]) -> list[tuple[str, str]]:
    """The (capture, segment) pairs in the rows, in order of first appearance."""
    return list(dict.fromkeys((row["capture"], row["segment"]) for row in rows))


def _lookup(rows: Sequence[dict]) -> dict:
    return {(row["capture"], row["segment"], row["variant"]): row for row in rows}


def wins_losses(rows: Sequence[dict], variant: str, baseline: str, reference: str, name: str,
                decimals: int = 2) -> tuple[int, int, int]:
    """(wins, losses, ties) of ``variant`` against ``baseline`` over the segments where
    both have the metric. Lower is better; values equal after rounding are ties."""
    table = _lookup(rows)
    wins = losses = ties = 0
    for capture, segment in segment_keys(rows):
        ours, theirs = table.get((capture, segment, variant)), table.get((capture, segment, baseline))
        if ours is None or theirs is None:
            continue
        a, b = metric(ours, reference, name), metric(theirs, reference, name)
        if a is None or b is None:
            continue
        a, b = round(a, decimals), round(b, decimals)
        wins, losses, ties = wins + (a < b), losses + (a > b), ties + (a == b)
    return wins, losses, ties


# ------------------------------------------------------------------ tables
def _text(value, digits: int = 2) -> str:
    if value is None or value == "":
        return "-"
    return f"{value:.{digits}f}" if isinstance(value, float) else str(value)


def write_csv(path: Path, rows: Sequence[dict]) -> None:
    """Write tidy rows; the header is the union of keys (run keys first), blanks for None."""
    extra = sorted({key for row in rows for key in row} - set(RUN_KEYS))
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=[*RUN_KEYS, *extra], restval="")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: ("" if v is None else v) for k, v in row.items()})


def markdown_table(header: Sequence[str], body: Sequence[Sequence[str]]) -> str:
    """A Markdown table; the first column is left-aligned, the others right-aligned."""
    lines = ["| " + " | ".join(header) + " |",
             "|" + "|".join(["---"] + ["---:"] * (len(header) - 1)) + "|"]
    lines += ["| " + " | ".join(cells) + " |" for cells in body]
    return "\n".join(lines)


def matrix_table(rows: Sequence[dict], variants: Sequence[Variant], reference: str, name: str,
                 baseline: str | None = None, digits: int = 2) -> str:
    """Variants down, segments across, one metric in the cells, plus the mean over the
    segments and wins/losses/ties against ``baseline`` (lower is better)."""
    table, keys = _lookup(rows), segment_keys(rows)
    several = len({capture for capture, _ in keys}) > 1
    header = ["variant"] + [f"{c}/{s}" if several else s for c, s in keys] + ["mean"]
    if baseline:
        header.append(f"W/L/T vs {baseline}")
    body = []
    for variant in variants:
        values = [metric(table[(c, s, variant.name)], reference, name)
                  if (c, s, variant.name) in table else None for c, s in keys]
        present = [v for v in values if v is not None]
        cells = [variant.label] + [_text(v, digits) for v in values]
        cells.append(_text(float(np.mean(present)), digits) if present else "-")
        if baseline:
            cells.append("reference" if variant.name == baseline else
                         "/".join(map(str, wins_losses(rows, variant.name, baseline, reference, name))))
        body.append(cells)
    return markdown_table(header, body)


def long_table(rows: Sequence[dict], columns: Sequence[tuple[str, str, int]]) -> str:
    """One line per (segment, variant). ``columns`` = (header, row key or
    "primary:<metric>", digits)."""
    several = len({row["capture"] for row in rows}) > 1
    body = []
    for row in rows:
        cells = [f"{row['capture']}/{row['segment']}" if several else row["segment"], row["label"]]
        for _, key, digits in columns:
            value = metric(row, "primary", key.split(":")[1]) if key.startswith("primary:") else row.get(key)
            cells.append(_text(value, digits))
        body.append(cells)
    table = markdown_table(["segment", "variant"] + [c[0] for c in columns], body)
    return table.replace("|---|---:|", "|---|---|", 1)   # the variant column is text too


def pooled_table(rows: Sequence[dict], variants: Sequence[Variant], baseline: str,
                 measures: Sequence[tuple[str, str, str]]) -> str:
    """Across all segments of all captures: for each measure (title, reference, metric)
    the number of segments that have it, mean, median and wins/losses/ties vs ``baseline``."""
    header = ["variant"]
    for title, _, _ in measures:
        header += [f"{title}: n", "mean", "median", "W/L/T"]
    body = []
    for variant in variants:
        cells = [variant.label]
        for _, reference, name in measures:
            values = [metric(r, reference, name) for r in rows if r["variant"] == variant.name]
            values = [v for v in values if v is not None]
            cells += [str(len(values)),
                      _text(float(np.mean(values))) if values else "-",
                      _text(float(np.median(values))) if values else "-",
                      "reference" if variant.name == baseline else
                      "/".join(map(str, wins_losses(rows, variant.name, baseline, reference, name)))]
        body.append(cells)
    return markdown_table(header, body)


REFERENCE_NOTE = (
    "**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses "
    "predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 "
    "alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry "
    "(compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this "
    "few segments the tables show per-segment values and wins/losses only; no significance is claimed.")


def headline(rows: Sequence[dict]) -> tuple[str, str, str]:
    """(reference, metric, title) of the headline number: Sim3 ATE vs the primary
    pseudo-GT when any row has one, otherwise SE3 ATE vs ARKit."""
    if any(row.get("primary_ref") for row in rows):
        return "primary", "ate_sim3_cm", "ATE vs primary pseudo-GT, Sim3 (cm)"
    return "arkit", "ate_se3_cm", "ATE vs ARKit, SE3 (cm)"


def standard_sections(rows: Sequence[dict], variants: Sequence[Variant], baseline: str) -> list[str]:
    """The Markdown sections every experiment report shares: one variant-by-segment
    matrix per reference and alignment (ATE), then RPE against the primary pseudo-GT."""
    out = []
    for ref in reference_names(rows):
        kind = "the phone's own odometry" if ref == "arkit" else "pseudo-GT"
        for mode in (("se3", "sim3") if ref == "arkit" else ("sim3",)):
            out += [f"### ATE vs `{ref}` ({kind}, a reference, not ground truth), "
                    f"{mode.upper()} alignment, cm", "",
                    matrix_table(rows, variants, ref, f"ate_{mode}_cm", baseline), ""]
    if any(row.get("primary_ref") for row in rows):
        for name, title in (("rpe_step_cm", "RPE translation over one reference step (about 10 frames), cm"),
                            ("rpe_step_deg", "RPE rotation over one reference step, deg"),
                            ("rpe_1s_cm", "RPE translation over about 1 s, cm"),
                            ("rpe_1s_deg", "RPE rotation over about 1 s, deg")):
            digits = 3 if name.endswith("deg") else 2
            out += [f"### {title}, vs the primary pseudo-GT (Sim3-aligned)", "",
                    matrix_table(rows, variants, "primary", name, digits=digits), ""]
    return out


def output_dirs(rows: Sequence[dict]) -> dict[str, Path]:
    """``{capture: results/<capture>/design}`` for the captures in the rows, plus
    ``"_pooled"`` when there are several."""
    captures = list(dict.fromkeys(row["capture"] for row in rows))
    out = {capture: io.results_dir(capture) / "design" for capture in captures}
    if len(captures) > 1:
        out[POOLED] = io.results_dir(POOLED) / "design"
    return out


# ------------------------------------------------------------------ figures
def style_axis(ax) -> None:
    """Recessive axes and grid, shared by all experiment figures."""
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=8)
    ax.xaxis.label.set_color(INK)
    ax.yaxis.label.set_color(INK)
    ax.title.set_color(INK)


def log_axis(ax) -> None:
    """Logarithmic y axis with plain-number tick labels (1, 2, 5, 10, ...)."""
    from matplotlib.ticker import FixedLocator, NullLocator, ScalarFormatter
    ax.set_yscale("log")
    ax.yaxis.set_major_locator(FixedLocator([m * 10.0 ** e for e in range(-2, 5) for m in (1, 2, 5)]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.yaxis.set_major_formatter(ScalarFormatter())


def new_figure(n_rows: int, n_cols: int, width: float, height: float, **kwargs):
    """A matplotlib figure with a white surface (Agg backend, nothing is shown)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(n_rows, n_cols, figsize=(width, height), squeeze=False,
                             facecolor="white", **kwargs)
    return fig, axes


def save_figure(fig, path: Path) -> None:
    import matplotlib.pyplot as plt
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=160, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ------------------------------------------------------------------ one experiment, end to end
def add_arguments(parser) -> None:
    """The command-line arguments every experiment script takes."""
    parser.add_argument("captures", nargs="+", help="capture name(s) (configs/<capture>.json)")
    parser.add_argument("--segment", default=None, help="one segment (default: all)")


def write_outputs(rows: Sequence[dict], stem: str, title: str, variants: Sequence[Variant],
                  baseline: str, intro: Sequence[str],
                  sections: Callable[[Sequence[dict]], list[str]] | None = None,
                  figure: Callable[[Sequence[dict], Path], str | None] | None = None,
                  pooled_measures: Sequence[tuple[str, str, str]] | None = None,
                  log: Callable[[str], None] | None = print) -> list[Path]:
    """Write ``<stem>.csv``, ``<stem>.md`` and ``<stem>.png`` to ``results/<capture>/design/``
    for each capture in ``rows``, and a pooled CSV + table to ``results/_pooled/design/``
    when there are several captures.

    ``intro`` are Markdown lines placed under the title; ``sections(rows)`` returns extra
    Markdown lines for one capture's rows (after the standard ATE / RPE matrices);
    ``figure(rows, path)`` draws that capture's figure and returns its caption.
    """
    written = []
    for capture, folder in output_dirs(rows).items():
        folder.mkdir(parents=True, exist_ok=True)
        if capture == POOLED:
            measures = pooled_measures or [
                ("ATE vs primary pseudo-GT, Sim3 (cm)", "primary", "ate_sim3_cm"),
                ("ATE vs ARKit, SE3 (cm)", "arkit", "ate_se3_cm")]
            names = ", ".join(dict.fromkeys(row["capture"] for row in rows))
            lines = [f"# {title}: pooled over {names}", "", *intro, "", REFERENCE_NOTE, "",
                     f"Pooled over {len(segment_keys(rows))} segments. `n` is the number of segments "
                     f"that have the reference; W/L/T counts segments where the variant is "
                     f"better / worse / tied with `{baseline}`. Ties are decided after rounding both values to two "
                     f"decimals, also for degree columns, which are printed with three.", "",
                     pooled_table(rows, variants, baseline, measures), ""]
            subset = list(rows)
        else:
            subset = [row for row in rows if row["capture"] == capture]
            lines = [f"# {title}: {capture}", "", *intro, "", REFERENCE_NOTE, ""]
            if figure:
                caption = figure(subset, folder / f"{stem}.png")
                if caption:
                    lines += [f"![{stem}]({stem}.png)", "", caption, ""]
                    written.append(folder / f"{stem}.png")
            lines += standard_sections(subset, variants, baseline)
            if sections:
                lines += sections(subset)
        write_csv(folder / f"{stem}.csv", subset)
        (folder / f"{stem}.md").write_text("\n".join(lines).rstrip() + "\n")
        written += [folder / f"{stem}.csv", folder / f"{stem}.md"]
        if log:
            log(f"wrote {folder / stem}.csv/.md")
    return written
