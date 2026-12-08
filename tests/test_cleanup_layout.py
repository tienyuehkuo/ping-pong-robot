"""Compatibility paths and documentation; not container execution."""
from pathlib import Path
import re
import pytest

ROOT = Path(__file__).resolve().parents[1]
DEMOS = ["bearing-flight", "calibrated", "closed-loop", "interception-comparison", "multiview", "rgb", "solver-flight", "timing"]

@pytest.mark.parametrize("name", DEMOS)
def test_compose_compatibility_entrypoint(name):
    canonical = ROOT / "docker" / "compose" / f"compose.{name}.yaml"
    wrapper = ROOT / f"compose.{name}.yaml"
    assert f"path: docker/compose/compose.{name}.yaml" in wrapper.read_text()
    config = canonical.read_text()
    assert "context: ../.." in config
    dockerfile = re.search(r"dockerfile: (.+)", config).group(1)
    assert (ROOT / dockerfile).is_file()
    assert "127.0.0.1:" in config

@pytest.mark.parametrize("name", ["Dockerfile"] + [f"Dockerfile.{n}" for n in DEMOS if n != "interception-comparison"])
def test_root_dockerfile_is_canonical_alias(name):
    alias = ROOT / name
    assert alias.is_symlink()
    assert alias.resolve() == ROOT / "docker" / name
    assert alias.read_bytes() == (ROOT / "docker" / name).read_bytes()

@pytest.mark.parametrize("guide", ["README.md", "docs/README.md", "docs/research-index.md", "docs/repository-layout.md", "docs/demos/README.md", "docs/demos/closed-loop.md", "docs/demos/multiview.md", "docs/demos/rgb.md", "docs/demos/timing.md"])
def test_maintained_navigation_links_resolve(guide):
    path = ROOT / guide
    for target in re.findall(r"\]\(([^)]+)\)", path.read_text()):
        if re.match(r"(?:https?://|mailto:|#|/)", target):
            continue
        assert (path.parent / target.split("#")[0]).exists(), (guide, target)
