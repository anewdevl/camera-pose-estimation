"""The sweep helper and the three design-question scripts, on a small synthetic scene."""
import csv
import dataclasses
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from dtp import experiments as ex
from dtp import io, pipeline
from test_dtp_pipeline import _synthetic_segment

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
VARIANTS = [ex.Variant("default", "default", {}, "main"),
            ex.Variant("kabsch", "plain Kabsch", {"solver": {"method": "kabsch"}}, "main"),
            ex.Variant("consecutive", "consecutive", {"chaining": {"mode": "consecutive"}}, "other")]


def _script(name: str):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _references(data, T_true, with_pseudo_gt: bool) -> dict:
    refs = {}
    if with_pseudo_gt:   # every 4th frame, arbitrary scale, like a 3D model's prediction
        T = T_true[::4].copy()
        T[:, :3, 3] *= 0.5
        refs["pi3x_k"] = io.Reference("pi3x_k", T, data.frame_idx[::4], metric=False, kind="pseudo_gt")
    refs["arkit"] = io.Reference("arkit", data.T_wc_arkit, data.frame_idx, metric=True, kind="arkit")
    return refs


def _short(data, T_true, n: int = 12):
    """The first ``n`` frames of a segment (keeps the script tests fast)."""
    tracks = dataclasses.replace(data.tracks, uv=data.tracks.uv[:n], vis=data.tracks.vis[:n],
                                 conf=data.tracks.conf[:n], frame_idx=data.tracks.frame_idx[:n])
    cut = {f: getattr(data, f)[:n] for f in ("frame_idx", "timestamps", "depth", "K_depth", "K_rgb",
                                             "conf", "K_conf", "T_wc_arkit")}
    return dataclasses.replace(data, tracks=tracks, **cut), T_true[:n]


@pytest.fixture(scope="module")
def scene():
    data, T_true = _synthetic_segment()
    return data, T_true


@pytest.fixture(scope="module")
def rows(scene):
    data, T_true = scene
    return ex.run_variants(data, _references(data, T_true, True), VARIANTS)[0]


def test_merge_overrides_merges_blocks_key_by_key():
    merged = ex.merge_overrides({"filters": {"visibility": False}, "tracks": "a.npz"},
                                {"filters": {"edge_tol": None}}, {"solver": {"refit": False}})
    assert merged == {"filters": {"visibility": False, "edge_tol": None}, "tracks": "a.npz",
                      "solver": {"refit": False}}


def test_default_variant_row_equals_the_pipeline(scene, rows):
    data, T_true = scene
    result = pipeline.run_on_data(data)
    expected = pipeline.evaluate(result, _references(data, T_true, True))
    row = rows[0]
    assert row["variant"] == "default" and row["primary_ref"] == "pi3x_k"
    assert row["pi3x_k__ate_sim3_cm"] == expected["pi3x_k"]["sim3"]["ate_rmse_cm"]
    assert row["arkit__ate_se3_cm"] == expected["arkit"]["se3"]["ate_rmse_cm"]
    assert row["arkit__ate_sim3_cm"] == expected["arkit"]["sim3"]["ate_rmse_cm"]
    assert row["arkit__drift_pct"] == expected["arkit"]["se3"]["drift"]["final_trans_pct"]
    assert row["n_failed_pairs"] == 0 and row["n_pairs"] == len(data.frame_idx) - 1
    assert row["kept_pct"] == pytest.approx(100.0 * result.kept["combined"])
    assert ex.metric(row, "primary", "ate_sim3_cm") == row["pi3x_k__ate_sim3_cm"] < 0.5


def test_rows_are_flat_and_cover_every_variant(rows):
    assert [r["variant"] for r in rows] == ["default", "kabsch", "consecutive"]
    assert all(isinstance(v, (int, float, str, type(None))) for r in rows for v in r.values())
    assert rows[1]["median_inlier_ratio"] == 1.0          # plain Kabsch uses every point
    assert ex.reference_names(rows) == ["pi3x_k", "arkit"]


def test_arkit_only_segment_still_gives_rows(scene):
    data, T_true = scene
    rows = ex.run_variants(data, _references(data, T_true, False), VARIANTS[:1])[0]
    assert rows[0]["primary_ref"] == "" and ex.metric(rows[0], "primary", "ate_sim3_cm") is None
    assert rows[0]["arkit__ate_se3_cm"] < 0.5
    assert ex.headline(rows)[:2] == ("arkit", "ate_se3_cm")


def test_variant_names_must_be_unique(scene):
    data, T_true = scene
    with pytest.raises(ValueError):
        ex.run_variants(data, {}, [VARIANTS[0], VARIANTS[0]])


def test_drift_curve_ends_at_the_reported_drift(scene):
    data, T_true = scene
    refs = _references(data, T_true, True)
    result = pipeline.run_on_data(data)
    report = pipeline.evaluate(result, refs)
    for name, mode in (("arkit", "se3"), ("pi3x_k", "sim3")):
        curve = ex.drift_curve(result.T_wc, data.frame_idx, data.timestamps, refs[name])
        assert len(curve["time_s"]) == len(refs[name].frame_idx) and curve["time_s"][0] == 0.0
        assert curve["trans_err_cm"][-1] == pytest.approx(report[name][mode]["drift"]["final_trans_cm"])
        assert curve["rot_err_deg"][-1] == pytest.approx(report[name][mode]["drift"]["final_rot_deg"])


def _row(capture, segment, variant, value, primary="pi3x_k"):
    row = dict(capture=capture, segment=segment, variant=variant, label=variant.upper(),
               primary_ref=primary, arkit__ate_se3_cm=value + 1.0)
    if primary:
        row[f"{primary}__ate_sim3_cm"] = value
    return row


def test_wins_losses_and_tables():
    rows = [_row("c1", "easy", "a", 1.0), _row("c1", "easy", "b", 2.0),
            _row("c1", "hard", "a", 3.004), _row("c1", "hard", "b", 3.0),
            _row("c2", "s", "a", 5.0, primary=""), _row("c2", "s", "b", 4.0, primary="")]
    assert ex.wins_losses(rows, "a", "b", "primary", "ate_sim3_cm") == (1, 0, 1)   # c2 has no pseudo-GT
    assert ex.wins_losses(rows, "a", "b", "arkit", "ate_se3_cm") == (1, 1, 1)
    variants = [ex.Variant("a", "A", {}), ex.Variant("b", "B", {})]
    lines = ex.matrix_table(rows, variants, "primary", "ate_sim3_cm", baseline="b").splitlines()
    assert lines[0] == "| variant | c1/easy | c1/hard | c2/s | mean | W/L/T vs b |"
    assert lines[2] == "| A | 1.00 | 3.00 | - | 2.00 | 1/0/1 |"
    assert lines[3] == "| B | 2.00 | 3.00 | - | 2.50 | reference |"
    pooled = ex.pooled_table(rows, variants, "b", [("pgt", "primary", "ate_sim3_cm"),
                                                   ("arkit", "arkit", "ate_se3_cm")]).splitlines()
    assert pooled[2] == "| A | 2 | 2.00 | 2.00 | 1/0/1 | 3 | 4.00 | 4.00 | 1/1/1 |"


def test_write_csv_round_trip(tmp_path, rows):
    ex.write_csv(tmp_path / "t.csv", rows)
    with (tmp_path / "t.csv").open() as handle:
        read = list(csv.DictReader(handle))
    assert [r["variant"] for r in read] == [r["variant"] for r in rows]
    assert list(read[0])[:3] == ["capture", "segment", "variant"]
    assert float(read[0]["pi3x_k__ate_sim3_cm"]) == pytest.approx(rows[0]["pi3x_k__ate_sim3_cm"])


def test_declared_variants_are_valid_configs_and_contain_the_default():
    default = pipeline.load_config()
    for name in ("exp_points", "exp_solvers", "exp_chaining"):
        module = _script(name)
        names = [v.name for v in module.VARIANTS]
        assert len(set(names)) == len(names) and module.BASELINE in names
        configs = {v.name: pipeline.load_config(v.override) for v in module.VARIANTS}   # raises on a bad key
        assert configs[module.BASELINE] == default
    points = _script("exp_points")
    f0 = pipeline.load_config(points.VARIANTS[0].override)["filters"]
    assert points.VARIANTS[0].name == "F0_all_tracked__ransac"
    assert not f0["visibility"] and all(f0[k] is None for k in f0 if k != "visibility")
    assert len(points.VARIANTS) == 2 * len(points.FILTER_SETS)
    solver_cfgs = [pipeline.load_config(v.override)["solver"] for v in _script("exp_solvers").VARIANTS[:3]]
    assert [(c["method"], c["refit"]) for c in solver_cfgs] == [
        ("kabsch", True), ("ransac_kabsch", False), ("ransac_kabsch", True)]


@pytest.mark.parametrize("name,stem", [("exp_points", "points"), ("exp_solvers", "solvers"),
                                       ("exp_chaining", "chaining")])
def test_scripts_write_per_capture_and_pooled_outputs(name, stem, scene, tmp_path, monkeypatch):
    """Two captures, one with a pseudo-GT and one with ARKit only, through each script's
    own variants, tables and figure."""
    data, T_true = _short(*scene)
    module = _script(name)
    monkeypatch.setattr(io, "REPO_ROOT", tmp_path)
    quick = pipeline.load_config({"solver": {"iters": 16}})      # fewer hypotheses: speed only
    (tmp_path / "default.json").write_text(json.dumps(quick))
    monkeypatch.setattr(pipeline, "DEFAULT_CONFIG_PATH", tmp_path / "default.json")
    segments = [(data, _references(data, T_true, True)),
                (dataclasses.replace(data, capture="arkit_only"), _references(data, T_true, False))]
    monkeypatch.setattr(module.ex, "iter_segments", lambda captures, segment=None: iter(segments))
    assert module.main(["synthetic", "arkit_only"]) == 0
    for capture in ("synthetic", "arkit_only", "_pooled"):
        folder = tmp_path / "results" / capture / "design"
        assert (folder / f"{stem}.csv").is_file()
        text = (folder / f"{stem}.md").read_text()
        assert "not ground truth" in text
        assert (folder / f"{stem}.png").is_file() == (capture != "_pooled")
    with (tmp_path / "results" / "_pooled" / "design" / f"{stem}.csv").open() as handle:
        pooled = list(csv.DictReader(handle))
    assert len(pooled) == 2 * len(module.VARIANTS)
    assert "vs `pi3x_k`" not in (tmp_path / "results" / "arkit_only" / "design" / f"{stem}.md").read_text()
