"""Canonical source layout and navigation checks; not container execution."""
from pathlib import Path
import re
import pytest

ROOT = Path(__file__).resolve().parents[1]
DEMOS = ["bearing-flight", "calibrated", "closed-loop", "interception-comparison", "multiview", "rgb", "solver-flight", "timing"]

@pytest.mark.parametrize("name", DEMOS)
def test_compose_has_one_canonical_location(name):
    canonical = ROOT / "docker" / "compose" / f"compose.{name}.yaml"
    assert not (ROOT / f"compose.{name}.yaml").exists()
    config = canonical.read_text()
    assert "context: ../.." in config
    assert "include:" not in config
    dockerfile = re.search(r"dockerfile: (.+)", config).group(1)
    assert (ROOT / dockerfile).is_file()
    assert "127.0.0.1:" in config

@pytest.mark.parametrize("name", ["Dockerfile"] + [f"Dockerfile.{n}" for n in DEMOS if n != "interception-comparison"])
def test_dockerfiles_have_no_root_aliases(name):
    assert not (ROOT / name).exists()
    canonical = ROOT / "docker" / name
    assert canonical.is_file()
    assert not canonical.is_symlink()

def test_only_main_readme_is_at_root():
    assert sorted(p.name for p in ROOT.glob("README*.md")) == ["README.md"]

@pytest.mark.parametrize("guide", ["README.md", "docs/README.md", "docs/research-index.md", "docs/repository-layout.md", "docs/demos/README.md", "docs/demos/closed-loop.md", "docs/demos/multiview.md", "docs/demos/rgb.md", "docs/demos/timing.md"])
def test_maintained_navigation_and_launch_paths_resolve(guide):
    path = ROOT / guide
    content = path.read_text()
    for target in re.findall(r"\]\(([^)]+)\)", content):
        if re.match(r"(?:https?://|mailto:|#|/)", target):
            continue
        assert (path.parent / target.split("#")[0]).exists(), (guide, target)
    for command_path in re.findall(r"docker (?:compose|build) -f ([\w./-]+)", content):
        assert (ROOT / command_path).is_file(), (guide, command_path)


def test_calibration_source_hashes_resolve_before_acquisition(monkeypatch, tmp_path):
    from ping_pong_sim.experiments import calibrate_contact_study as study
    class ReachedAcquisition(Exception):
        pass
    def stop_before_expensive_acquisition(*args):
        raise ReachedAcquisition
    monkeypatch.chdir(ROOT)
    monkeypatch.setattr(study, "ROOT", tmp_path)
    monkeypatch.setattr(study, "acquire", stop_before_expensive_acquisition)
    with pytest.raises(ReachedAcquisition):
        study.main()
    assert (tmp_path / "preregistered-targets.json").is_file()
