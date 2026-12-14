"""The planning logic of ``scripts/run_all.py`` and the pooling of ``scripts/pool_optional.py``,
on hand-made states and tiny synthetic result files."""
import csv
import importlib.util
import json
import sys
from pathlib import Path

import pytest

from dtp import io

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


def load(name: str):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


run_all = load("run_all")
pool = load("pool_optional")


def full_state(name: str, **changes) -> "run_all.CaptureState":
    state = dict(config=True, segments_with_tracks=("full",), segments_without_tracks=(),
                 segments_without_pseudo_gt=(), model_depth=("depth_promptda", "depth_vda"),
                 other_tracks=("tracks_tapir.npz",))
    state.update(changes)
    return run_all.CaptureState(name, **state)


def planned(jobs, step):
    return [job for job in jobs if job.step == step]


# ------------------------------------------------------------------ run_all: step selection
def test_selected_steps_keep_the_fixed_order():
    assert run_all.selected_steps(None, None) == list(run_all.STEP_NAMES)
    assert run_all.selected_steps("pool,pipeline", None) == ["pipeline", "pool"]
    assert "demo" not in run_all.selected_steps(None, "demo, icp")
    assert run_all.selected_steps("depth,icp", "icp") == ["depth"]


def test_unknown_step_is_an_error():
    with pytest.raises(ValueError, match="unknown step"):
        run_all.selected_steps("pipelin", None)


# ------------------------------------------------------------------ run_all: the plan
def test_plan_calls_multi_capture_scripts_once_and_the_others_per_capture():
    states = [full_state("a"), full_state("b")]
    jobs, notes = run_all.plan(states, list(run_all.STEP_NAMES))
    assert notes == []
    for step in ("evaluate", "points", "solvers", "chaining", "failure"):
        (job,) = planned(jobs, step)
        assert job.captures == ("a", "b") and not job.skip and job.target == "all"
    for step in ("pipeline", "depth", "trackers", "icp", "demo"):
        assert [job.captures for job in planned(jobs, step)] == [("a",), ("b",)]
    (last,) = planned(jobs, "pool")
    assert jobs[-1] is last and last.captures == () and last.command[-1].endswith("pool_optional.py")
    order = list(dict.fromkeys(job.step for job in jobs))
    assert order == list(run_all.STEP_NAMES)


def test_missing_optional_inputs_skip_only_their_step():
    state = full_state("a", model_depth=(), other_tracks=(), segments_without_pseudo_gt=("full",))
    jobs, notes = run_all.plan([state], list(run_all.STEP_NAMES))
    skipped = {job.step: job.skip for job in jobs if job.skip}
    assert set(skipped) == {"depth", "trackers"}
    assert "model depth" in skipped["depth"] and "alternative tracks" in skipped["trackers"]
    assert any("ARKit only" in note for note in notes)
    assert not planned(jobs, "icp")[0].skip and not planned(jobs, "failure")[0].skip


def test_capture_without_tracks_or_config_is_left_out_but_the_others_run():
    states = [full_state("good"),
              full_state("untracked", segments_with_tracks=(), segments_without_tracks=("full",)),
              run_all.CaptureState("ghost", config=False)]
    jobs, notes = run_all.plan(states, ["pipeline", "evaluate", "icp"])
    assert planned(jobs, "evaluate")[0].captures == ("good",)
    by_target = {job.target: job.skip for job in planned(jobs, "pipeline")}
    assert by_target["good"] == "" and "tracks.npz" in by_target["untracked"] and "config" in by_target["ghost"]
    assert len(notes) == 2

    jobs, _ = run_all.plan(states[1:], ["evaluate"])
    assert jobs[0].skip == "no capture with tracks"


def test_summary_lists_what_ran_was_skipped_and_failed():
    jobs, notes = run_all.plan([full_state("a", model_depth=())], ["pipeline", "depth", "icp"])
    jobs[0].status, jobs[0].seconds = "ok", 12.0
    jobs[2].status = "failed"
    text = run_all.summary(jobs, notes, dry_run=False)
    assert "ran 2, ok 1, failed 1, skipped 1" in text
    assert "FAILED: icp a (see results/_logs/run_all_icp_a.log)" in text
    assert "no model depth" in text
    dry = run_all.summary(run_all.plan([full_state("a")], ["pipeline"])[0], [], dry_run=True)
    assert "would run" in dry and "nothing was executed" in dry


# ------------------------------------------------------------------ run_all: probing and running
@pytest.fixture()
def tree(tmp_path, monkeypatch):
    """A fake repository: {configs,cache,results} under one root."""
    root = tmp_path
    (root / "configs").mkdir(parents=True)
    monkeypatch.setattr(io, "REPO_ROOT", root)
    monkeypatch.setattr(io, "CONFIG_DIR", root / "configs")
    (root / "configs" / "cap.json").write_text(json.dumps(
        {"capture": "data/cap", "segments": {"s1": {"start": 0, "end": 5}, "s2": {"start": 5, "end": 9}}}))
    return tmp_path


def test_probe_reads_the_cache(tree):
    cache = tree / "cache" / "cap"
    (cache / "s1" / "depth_vda").mkdir(parents=True)
    for name in ("tracks.npz", "traj_pgt_pi3x_k.npz", "tracks_tapir.npz"):
        (cache / "s1" / name).touch()
    (cache / "s2").mkdir(parents=True)
    (cache / "s2" / "tracks.npz").touch()
    (cache / "s2" / "tracks_preview.mp4").touch()

    state = run_all.probe("cap")
    assert state.segments_with_tracks == ("s1", "s2") and state.segments_without_tracks == ()
    assert state.segments_without_pseudo_gt == ("s2",)
    assert state.model_depth == ("depth_vda",) and state.other_tracks == ("tracks_tapir.npz",)
    assert run_all.probe("missing").config is False


def test_dry_run_executes_nothing(tree, monkeypatch, capsys):
    monkeypatch.setattr(run_all.subprocess, "run", lambda *a, **k: pytest.fail("a step was executed"))
    assert run_all.main(["cap", "--dry-run"]) == 0
    out = capsys.readouterr().out
    assert "dry run" in out and "no tracks.npz" in out
    assert not (tree / "results").exists()


def test_main_runs_steps_in_order_logs_them_and_reports_failure(tree, monkeypatch, capsys):
    (tree / "cache" / "cap" / "s1").mkdir(parents=True)
    (tree / "cache" / "cap" / "s1" / "tracks.npz").touch()
    calls = []

    class Done:
        def __init__(self, code):
            self.returncode = code

    def fake_run(command, cwd, stdout, stderr):
        calls.append(Path(command[1]).name)
        stdout.write("step output\n")
        return Done(1 if command[1].endswith("exp_icp.py") else 0)

    monkeypatch.setattr(run_all.subprocess, "run", fake_run)
    assert run_all.main(["cap", "--skip", "demo"]) == 1
    assert calls == ["run_pipeline.py", "evaluate.py", "exp_points.py", "exp_solvers.py", "exp_chaining.py",
                     "failure_analysis.py", "exp_icp.py", "pool_optional.py"]      # no depth / trackers inputs
    logs = tree / "results" / "_logs"
    assert "step output" in (logs / "run_all_icp_cap.log").read_text()
    assert (logs / "run_all_pool_all.log").exists()
    out = capsys.readouterr().out
    assert "FAILED: icp cap" in out and "ran 8, ok 7, failed 1" in out


# ------------------------------------------------------------------ pool_optional
def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def icp_row(segment, variant, ate, se3, pgt=True):
    return dict(segment=segment, variant=variant, ate_pgt_cm=ate if pgt else "", rpe_step_cm=1.0,
                rpe_step_deg=0.5, ate_arkit_se3_cm=se3, ate_arkit_sim3_cm=se3, scale_arkit=1.0)


@pytest.fixture()
def results(tmp_path, monkeypatch):
    monkeypatch.setattr(io, "REPO_ROOT", tmp_path)
    root = tmp_path / "results"
    write_csv(root / "capA" / "optional" / "icp.csv",
              [icp_row("s1", "default", 4.0, 3.0), icp_row("s1", "default+icp", 2.0, 5.0),
               icp_row("s2", "default", 6.0, 3.0), icp_row("s2", "default+icp", 3.0, 1.0)])
    write_csv(root / "capB" / "optional" / "icp.csv",                      # ARKit only: no pseudo-GT
              [icp_row("full", "default", 0, 2.0, pgt=False), icp_row("full", "default+icp", 0, 2.0, pgt=False)])
    head = dict(capture="capA", segment="s1", kind="estimate", a="ours", b="pi3x_k", alignment="sim3",
                n_frames=45, scale=1.2, ate_cm=4.0, rpe_step_cm=1.0, rpe_step_deg=0.5, rpe_1s_cm=2.0,
                rpe_1s_deg=0.9, step_frames=10, metric_scale=1.2, headline=1)
    write_csv(root / "capA" / "evaluation" / "metrics.csv", [
        head,
        {**head, "b": "arkit", "alignment": "se3", "n_frames": 450, "scale": 1.0, "ate_cm": 3.0, "headline": 0},
        {**head, "b": "arkit", "n_frames": 450, "scale": 0.9, "ate_cm": 2.5, "headline": 0},
        {**head, "kind": "cross_reference", "a": "pi3x_k", "b": "arkit", "ate_cm": 2.0, "headline": 0}])
    (root / "capA" / "s1").mkdir()
    (root / "capA" / "s1" / "metrics_default.json").write_text(json.dumps(
        {"n_failed_pairs": 0, "median_inliers": 500.0, "kept": {"combined": 0.3},
         "references": {"arkit": {"se3": {"drift": {"path_length_m": 3.5}}}}}))
    write_csv(root / "capA" / "failure_analysis" / "pairs.csv",
              [dict(segment="s1", depth_median_m=d) for d in (1.0, 2.0, 4.0)])
    (root / "_pooled").mkdir()
    return root


def test_pool_optional_counts_wins_and_means_over_segments(results):
    assert pool.main([]) == 0
    text = (results / "_pooled" / "optional" / "icp.md").read_text()
    row = next(line for line in text.splitlines() if line.startswith("| default+icp | 2 |"))
    cells = [c.strip() for c in row.strip("|").split("|")]
    # pseudo-GT ATE: 2 segments (capB has none), mean 2.5, median 2.5, 2 wins; ARKit SE3: 3 segments, 1/1/1
    assert cells[1:5] == ["2", "2.50", "2.50", "2/0/0"]
    assert cells[5:9] == ["3", "2.67", "2.00", "1/1/1"]
    assert "capA/s1" in text and "capB/full" in text and "not ground truth" in text
    with (results / "_pooled" / "optional" / "icp.csv").open() as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 6 and rows[0]["capture"] == "capA" and rows[-1]["capture"] == "capB"
    assert not (results / "_pooled" / "optional" / "depth.md").exists()       # no depth.csv anywhere


def test_pool_trackers_marks_differences_against_the_noise_floor(results):
    """Pairs of trackers are compared with the segment's floor (capA/s1: 2.0 cm; s2 has none),
    and the re-tracked run with other query points stays out of the pooled tables."""
    ates = {"s1": {"cotracker3": 4.0, "cotracker3_offline": 1.5, "tapir": 3.0, "cotracker3_fromscratch": 9.0},
            "s2": {"cotracker3": 6.0, "cotracker3_offline": 5.0, "tapir": 7.0}}
    write_csv(results / "capA" / "optional" / "trackers.csv",
              [icp_row(segment, variant, ate, 3.0) for segment, row in ates.items() for variant, ate in row.items()])
    assert pool.main([]) == 0
    text = (results / "_pooled" / "optional" / "trackers.md").read_text()
    pooled, rest = text.split("## Differences against the reference noise floor")
    floor, apart = rest.split("## Reported apart")
    assert "cotracker3_fromscratch" not in pooled and "cotracker3_fromscratch" not in floor
    assert "| cotracker3_offline | 2 | 3.25 | 3.25 | 2/0/0 |" in pooled
    line = lambda start: next(l for l in floor.splitlines() if l.startswith(start))  # noqa: E731
    assert line("| `cotracker3_offline` minus `cotracker3` |").split("|")[2:5] == [
        " **-2.50** (floor 2.00: **yes**) ", " -1.00 (no floor) ", " 1 / 0 / 0 "]
    assert "-1.00 (floor 2.00: no)" in line("| `tapir` minus `cotracker3` |")
    assert "+1.50 (floor 2.00: no)" in line("| `tapir` minus `cotracker3_offline` |")
    assert "| `tapir` vs `cotracker3_offline` | 2 | 0 / 0 / 1 | 0/2/0 |" in floor
    assert "locotrack" not in floor                                           # no such rows: pair left out
    assert "different query points" in apart and "| 9.00 |" in apart and "| 4.00 |" in apart


def test_pool_evaluation_table(results):
    pool.main([])
    (row,) = pool.evaluation_rows(results, ["capA", "capB"], log=lambda _: None)
    assert row["pgt_ate_cm"] == 4.0 and row["floor_ate_cm"] == 2.0
    assert row["arkit_se3_ate_cm"] == 3.0 and row["arkit_sim3_scale"] == 0.9
    assert row["failed_pairs"] == 0 and row["arkit_path_length_m"] == 3.5
    assert row["kept_pct"] == pytest.approx(30.0) and row["median_depth_used_points_m"] == 2.0
    text = (results / "_pooled" / "evaluation.md").read_text()
    assert "| capA/s1 | 450 | 3.50 | 2.00 | pi3x_k | 4.00 |" in text


def test_pool_restricted_to_named_captures(results):
    pool.main(["capB"])
    text = (results / "_pooled" / "optional" / "icp.md").read_text()
    assert "capA" not in text and "pooled over capB\n" in text
    assert not (results / "_pooled" / "evaluation.md").exists()               # capB has no evaluation


def test_plane_lag_needs_a_full_segment_and_raw_data():
    states = [full_state("table"), full_state("room", segments_with_tracks=("easy", "hard")),
              full_state("nodata", raw_data=False)]
    jobs = {job.target: job.skip for job in run_all.plan(states, ["plane_lag"])[0]}
    assert jobs["table"] == "" and "full" in jobs["room"] and "data/" in jobs["nodata"]
