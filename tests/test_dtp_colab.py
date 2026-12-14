"""The Colab path on synthetic data: bundle -> stub tracks round trip, the GPU-memory
poller, and the checks of ``scripts/import_colab.py``. No GPU, no network."""
import importlib.util
import json
import zipfile
from pathlib import Path

import numpy as np
import pytest

from dtp import trackers
from dtp.depth_sources import save_model_depth
from dtp.tracks import Tracks, load_tracks, save_tracks
from helpers import smooth_trajectory

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
CAPTURE, SEGMENT, START, END = "syn", "a", 10, 40


def load_script(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


make_bundle = load_script(SCRIPTS / "make_colab_bundle.py", "dtp_make_colab_bundle")
import_colab = load_script(SCRIPTS / "import_colab.py", "dtp_import_colab")
run_colab = load_script(SCRIPTS / "colab" / "run_colab.py", "dtp_run_colab")


def synthetic_tracks(seed: int = 0, n_points: int = 25) -> Tracks:
    """Random tracks over frames START..END-1; a third of the points start later (re-seeded)."""
    rng = np.random.default_rng(seed)
    n = END - START
    start = np.where(np.arange(n_points) % 3 == 0, rng.integers(1, n - 1, n_points), 0)
    uv = rng.uniform(0, 100, (n, n_points, 2)).astype(np.float32)
    vis = np.arange(n)[:, None] >= start[None]
    return Tracks(uv, vis, vis.astype(np.float32), start, np.arange(START, END), dict(tracker="synthetic"))


@pytest.fixture
def project(tmp_path):
    """A capture config and a cache with one segment's tracks, both outside the repository."""
    configs, cache = tmp_path / "configs", tmp_path / "cache"
    configs.mkdir()
    (configs / f"{CAPTURE}.json").write_text(json.dumps(dict(
        capture=f"data/{CAPTURE}", segments={SEGMENT: dict(start=START, end=END)})))
    tracks = synthetic_tracks()
    save_tracks(cache / CAPTURE / SEGMENT / "tracks.npz", tracks)
    return dict(configs=configs, cache=cache, tracks=tracks, tmp=tmp_path)


def make_zip(path: Path, folder: Path) -> Path:
    """Zip everything under ``folder`` (paths relative to it)."""
    with zipfile.ZipFile(path, "w") as z:
        for file in sorted(p for p in folder.rglob("*") if p.is_file()):
            z.write(file, file.relative_to(folder).as_posix())
    return path


def run_import(project, archive: Path, **kwargs) -> dict:
    return import_colab.import_archive(archive, project["cache"], project["configs"], **kwargs)


# ------------------------------------------------------------------ bundle and setup
def test_bundle_round_trip_reproduces_the_query_set(project):
    bundle_zip = project["tmp"] / "colab_bundle.zip"
    manifest = make_bundle.build_bundle([CAPTURE], bundle_zip, project["cache"], project["configs"])
    source = project["cache"] / CAPTURE / SEGMENT / "tracks.npz"
    assert manifest["segments"] == [dict(capture=CAPTURE, segment=SEGMENT, queries=f"queries/{CAPTURE}__{SEGMENT}.npz",
                                         points=25, frames=END - START,
                                         tracks_sha256=make_bundle.sha256(source))]

    bundle, proj = project["tmp"] / "bundle", project["tmp"] / "proj"
    with zipfile.ZipFile(bundle_zip) as z:
        z.extractall(bundle)
    for name in ("setup_colab.py", "run_colab.py", "MANIFEST.json", "code/dtp/io.py",
                 "code/scripts/track_alt.py", "code/scripts/infer_depth.py",
                 "code/configs/default.json", f"code/configs/{CAPTURE}.json"):
        assert (bundle / name).is_file(), name
    setup = load_script(bundle / "setup_colab.py", "dtp_bundled_setup_colab")

    (stub_file,) = setup.write_stubs(bundle, proj)
    assert stub_file == proj / "cache" / CAPTURE / SEGMENT / "tracks.npz"
    stub, original = load_tracks(stub_file), project["tracks"]
    assert setup.is_stub(stub_file) and "stub" in stub.meta
    for got, want in zip(trackers.query_set(stub), trackers.query_set(original)):
        np.testing.assert_array_equal(got, want)
    np.testing.assert_array_equal(stub.frame_idx, original.frame_idx)
    np.testing.assert_array_equal(stub.vis, np.arange(END - START)[:, None] >= original.query_frame[None])

    save_tracks(stub_file, original)                     # real tracks are never replaced by a stub
    assert setup.write_stubs(bundle, proj) == []
    assert not setup.is_stub(stub_file)


def test_bundle_lists_a_segment_without_tracks_and_refuses_a_stub(project):
    (project["cache"] / CAPTURE / SEGMENT / "tracks.npz").unlink()
    manifest = make_bundle.build_bundle([CAPTURE], project["tmp"] / "b.zip", project["cache"], project["configs"])
    assert manifest["segments"] == [dict(capture=CAPTURE, segment=SEGMENT, queries=None)]

    stub = project["tracks"]
    stub.meta = dict(stub="x")
    save_tracks(project["cache"] / CAPTURE / SEGMENT / "tracks.npz", stub)
    with pytest.raises(ValueError, match="stub"):
        make_bundle.build_bundle([CAPTURE], project["tmp"] / "b.zip", project["cache"], project["configs"])


def test_setup_copies_a_capture_into_folders_that_do_not_exist_yet(tmp_path):
    setup = load_script(SCRIPTS / "colab" / "setup_colab.py", "dtp_setup_colab")
    drive = tmp_path / "drive"
    (drive / "clipA" / "depth").mkdir(parents=True)
    (drive / "clipA" / "odometry.csv").write_text("timestamp\n")
    (drive / "clipA" / "pseudo_gt").mkdir()
    with zipfile.ZipFile(drive / "clipB.zip", "w") as z:
        z.writestr("export/clipB/odometry.csv", "timestamp\n")

    assert setup.copy_capture(drive / "clipA", tmp_path / "proj" / "data" / "a")
    assert (tmp_path / "proj" / "data" / "a" / "depth").is_dir()
    assert not (tmp_path / "proj" / "data" / "a" / "pseudo_gt").exists()
    assert setup.copy_capture(drive / "clipB", tmp_path / "proj" / "data" / "b")
    assert (tmp_path / "proj" / "data" / "b" / "odometry.csv").is_file()
    assert not setup.copy_capture(drive / "nothing", tmp_path / "proj" / "data" / "c")

    assert setup.parse_drive_names(["a=clipA"], ["a", "b"]) == {"a": "clipA", "b": "b"}
    with pytest.raises(SystemExit):
        setup.parse_drive_names(["zzz=clipA"], ["a", "b"])


def test_memory_poller_keeps_the_peak():
    values = iter([100, 900, None, 300])
    poller = run_colab.MemoryPoller(read=lambda: next(values, 200), interval=0.01).start()
    import time
    time.sleep(0.2)
    assert poller.stop() == 900
    assert run_colab.MemoryPoller(read=lambda: None, interval=0.01).start().stop() is None


def test_run_colab_zips_real_outputs_but_not_stubs(project):
    cache, segment = project["cache"], project["cache"] / CAPTURE / SEGMENT
    save_tracks(segment / "tracks_tapir.npz", project["tracks"])
    assert [p.name for p in run_colab.collect(cache, [CAPTURE])[0]] == ["tracks_tapir.npz", "tracks.npz"]
    stub = project["tracks"]
    stub.meta = dict(stub="x")
    save_tracks(segment / "tracks.npz", stub)
    tracks, depth = run_colab.collect(cache, [CAPTURE])
    assert [p.name for p in tracks] == ["tracks_tapir.npz"] and depth == []
    run_colab.write_zip(project["tmp"] / "t.zip", tracks, cache)
    assert zipfile.ZipFile(project["tmp"] / "t.zip").namelist() == [f"{CAPTURE}/{SEGMENT}/tracks_tapir.npz"]


# ------------------------------------------------------------------ import: tracker files
def other_tracker(tracks: Tracks, shift: float = 0.0) -> Tracks:
    """Same query points (optionally shifted), different positions afterwards."""
    start, points = tracks.query_frame, np.arange(tracks.n_points)
    uv = tracks.uv + 3.0
    uv[start, points] = tracks.uv[start, points] + shift
    return Tracks(uv, tracks.vis, tracks.conf, start, tracks.frame_idx, dict(tracker="other"))


def test_import_accepts_matching_tracks_and_records_them(project):
    staging = project["tmp"] / "staging"
    save_tracks(staging / CAPTURE / SEGMENT / "tracks_tapir.npz", other_tracker(project["tracks"]))
    (staging / "colab_report.json").write_text(json.dumps(dict(jobs=[])))
    archive = make_zip(project["tmp"] / "dtp_tracks.zip", staging)

    record = run_import(project, archive)
    key = f"{CAPTURE}/{SEGMENT}/tracks_tapir.npz"
    imported = project["cache"] / CAPTURE / SEGMENT / "tracks_tapir.npz"
    assert list(record["imported"]) == [key] and not record["rejected"] and not record["refused"]
    assert record["imported"][key]["sha256"] == import_colab.sha256(imported)
    assert record["sha256"] == import_colab.sha256(archive) and record["colab_report"] == dict(jobs=[])
    assert not list(project["cache"].glob("_import_colab_*"))          # the scratch folder is gone

    (project["cache"] / "PROVENANCE_colab.json").write_text(json.dumps(dict(source="earlier, by hand")))
    path = import_colab.append_provenance(project["cache"], [record])
    provenance = json.loads(path.read_text())
    assert provenance["source"] == "earlier, by hand" and provenance["imports"] == [record]


def test_import_rejects_shifted_query_points_and_other_frames(project):
    staging = project["tmp"] / "staging"
    save_tracks(staging / CAPTURE / SEGMENT / "tracks_tapir.npz", other_tracker(project["tracks"], shift=0.5))
    moved = other_tracker(project["tracks"])
    moved.frame_idx = moved.frame_idx + 1
    save_tracks(staging / CAPTURE / SEGMENT / "tracks_locotrack.npz", moved)
    save_tracks(staging / CAPTURE / "elsewhere" / "tracks_tapir.npz", other_tracker(project["tracks"]))

    record = run_import(project, make_zip(project["tmp"] / "t.zip", staging))
    assert not record["imported"] and not record["refused"]
    assert "query pixels differ" in record["rejected"][f"{CAPTURE}/{SEGMENT}/tracks_tapir.npz"]
    assert "frames differ" in record["rejected"][f"{CAPTURE}/{SEGMENT}/tracks_locotrack.npz"]
    assert "no local tracks.npz" in record["rejected"][f"{CAPTURE}/elsewhere/tracks_tapir.npz"]
    assert sorted(p.name for p in (project["cache"] / CAPTURE / SEGMENT).iterdir()) == ["tracks.npz"]


def test_import_refuses_to_overwrite_unless_asked(project):
    staging = project["tmp"] / "staging"
    save_tracks(staging / CAPTURE / SEGMENT / "tracks_tapir.npz", other_tracker(project["tracks"]))
    archive = make_zip(project["tmp"] / "t.zip", staging)
    target = project["cache"] / CAPTURE / SEGMENT / "tracks_tapir.npz"

    assert run_import(project, archive, dry_run=True)["imported"] and not target.exists()
    assert run_import(project, archive)["imported"]
    first = target.read_bytes()
    target.write_bytes(first + b"local edit")
    again = run_import(project, archive)
    assert list(again["refused"]) == [f"{CAPTURE}/{SEGMENT}/tracks_tapir.npz"] and not again["imported"]
    assert target.read_bytes() == first + b"local edit"
    assert run_import(project, archive, overwrite=True)["imported"]
    assert target.read_bytes() == first
    assert import_colab.main([str(archive), "--cache-root", str(project["cache"])]) == 1   # refused -> exit 1


def test_import_accepts_new_tracks_only_for_the_configured_frames(project):
    (project["cache"] / CAPTURE / SEGMENT / "tracks.npz").unlink()
    good, bad, stub = project["tmp"] / "good", project["tmp"] / "bad", project["tmp"] / "stub"
    save_tracks(good / CAPTURE / SEGMENT / "tracks.npz", project["tracks"])
    wrong = synthetic_tracks()
    wrong.frame_idx = wrong.frame_idx + 5
    save_tracks(bad / CAPTURE / SEGMENT / "tracks.npz", wrong)
    stubbed = synthetic_tracks()
    stubbed.meta = dict(stub="x")
    save_tracks(stub / CAPTURE / SEGMENT / "tracks.npz", stubbed)

    assert "frames differ" in next(iter(run_import(project, make_zip(bad.with_suffix(".zip"), bad))["rejected"].values()))
    assert "stub" in next(iter(run_import(project, make_zip(stub.with_suffix(".zip"), stub))["rejected"].values()))
    assert run_import(project, make_zip(good.with_suffix(".zip"), good))["imported"]


# ------------------------------------------------------------------ import: depth folders
def depth_folder(folder: Path, frames: np.ndarray, value: float = 1.5) -> None:
    K = np.tile(np.array([[200.0, 0, 15.5], [0, 200.0, 11.5], [0, 0, 1]]), (len(frames), 1, 1))
    save_model_depth(folder, np.full((len(frames), 24, 32), value, np.float32), K, frames, dict(model="synthetic"))


def test_import_checks_depth_frames_against_the_tracks(project):
    frames = project["tracks"].frame_idx
    staging = project["tmp"] / "staging"
    depth_folder(staging / CAPTURE / SEGMENT / "depth_promptda", frames)
    depth_folder(staging / CAPTURE / SEGMENT / "depth_vda", frames[:-1])            # one frame short
    depth_folder(staging / CAPTURE / SEGMENT / "depth_shifted", frames + 1)
    depth_folder(staging / CAPTURE / SEGMENT / "depth_empty", frames, value=0.0)
    depth_folder(staging / CAPTURE / SEGMENT / "depth_nok", frames)
    (staging / CAPTURE / SEGMENT / "depth_nok" / "K.npy").unlink()

    record = run_import(project, make_zip(project["tmp"] / "dtp_depth.zip", staging))
    prefix = f"{CAPTURE}/{SEGMENT}/"
    assert list(record["imported"]) == [prefix + "depth_promptda"]
    assert "frame_idx differs" in record["rejected"][prefix + "depth_vda"]
    assert "frame_idx differs" in record["rejected"][prefix + "depth_shifted"]
    assert "zero everywhere" in record["rejected"][prefix + "depth_empty"]
    assert "missing K.npy" in record["rejected"][prefix + "depth_nok"]
    files = record["imported"][prefix + "depth_promptda"]
    assert set(files) == {"depth.npy", "K.npy", "frame_idx.npy", "notes.json"}
    assert "sha256" in files["K.npy"] and "sha256" not in files["depth.npy"]
    imported = project["cache"] / CAPTURE / SEGMENT / "depth_promptda"
    assert np.load(imported / "depth.npy").shape == (len(frames), 24, 32)
    assert not (project["cache"] / CAPTURE / SEGMENT / "depth_vda").exists()


# ------------------------------------------------------------------ import: pose files
def pose_file(path: Path, T: np.ndarray, frame_idx: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, T_wc=T, frame_idx=frame_idx, metric=np.bool_(False), info=json.dumps({}))


def test_import_requires_orthonormal_poses_inside_the_segment(project):
    frames = np.arange(START, END, 3)
    T = smooth_trajectory(len(frames))
    skewed = T.copy()
    skewed[2, :3, :3] += 1e-3                                  # what half-precision output looks like
    staging = project["tmp"] / "staging" / CAPTURE / SEGMENT
    pose_file(staging / "traj_pgt_vggt.npz", T, frames)
    pose_file(staging / "traj_pgt_pi3x_k.npz", skewed, frames)
    pose_file(staging / "traj_pgt_mapanything_k.npz", T, frames + 100)

    record = run_import(project, make_zip(project["tmp"] / "dtp_pgt.zip", project["tmp"] / "staging"))
    prefix = f"{CAPTURE}/{SEGMENT}/"
    assert list(record["imported"]) == [prefix + "traj_pgt_vggt.npz"]
    assert "not orthonormal" in record["rejected"][prefix + "traj_pgt_pi3x_k.npz"]
    assert "outside the segment" in record["rejected"][prefix + "traj_pgt_mapanything_k.npz"]


def test_import_refuses_archive_members_outside_the_scratch_folder(project):
    archive = project["tmp"] / "evil.zip"
    with zipfile.ZipFile(archive, "w") as z:
        z.writestr("../outside.npz", b"x")
    with pytest.raises(ValueError, match="unsafe"):
        run_import(project, archive)
    assert not list(project["cache"].glob("_import_colab_*"))
