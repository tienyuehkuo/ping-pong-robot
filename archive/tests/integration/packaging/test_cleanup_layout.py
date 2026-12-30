"""Canonical source layout and navigation checks; not container execution."""

from pathlib import Path
import re
import pytest

ROOT = Path(__file__).resolve().parents[3]
DOCKERFILE = 'Dockerfile'
COMPOSE = 'compose.yaml'


def test_only_one_supported_container_recipe_and_launch():
    assert sorted(p.relative_to(ROOT).as_posix() for p in ROOT.rglob('Dockerfile*')) == [DOCKERFILE]
    assert sorted(p.relative_to(ROOT).as_posix() for p in ROOT.rglob('compose*.yaml')) == [COMPOSE]
    assert not list(ROOT.glob('compose*.yml'))
    assert not list((ROOT / 'docker').rglob('*.yml'))
    assert not (ROOT / DOCKERFILE).is_symlink()
    assert not (ROOT / COMPOSE).is_symlink()
    config = (ROOT / COMPOSE).read_text()
    assert re.search(r'^      context: \.$', config, re.MULTILINE)
    assert 'include:' not in config
    assert re.search(r'dockerfile: (.+)', config).group(1) == DOCKERFILE
    assert '"127.0.0.1:8776:8080"' in config
    recipe = (ROOT / DOCKERFILE).read_text()
    assert 'ENTRYPOINT ["ping-pong-app"]' in recipe
    assert re.search(r'^  ping-pong-app:$', config, re.MULTILINE)
    assert 'pip wheel' in recipe
    assert 'cd /tmp && TEST_NATIVE_RENDER=1' in recipe
    assert 'USER demo' in recipe
    assert 'HEALTHCHECK' in recipe


@pytest.mark.parametrize(
    'guide',
    [ROOT / 'README.md', *sorted((ROOT / 'docs').rglob('*.md'))],
    ids=lambda p: p.relative_to(ROOT).as_posix(),
)
def test_all_documented_docker_commands_use_supported_packaging(guide):
    content = guide.read_text()
    if 'docker compose ' in content:
        assert (ROOT / COMPOSE).is_file()
    if 'docker build ' in content:
        assert (ROOT / DOCKERFILE).is_file()
    for command_path in re.findall(r'docker (?:compose|build) -f ([\w./-]+)', content):
        assert command_path in {DOCKERFILE, COMPOSE}, (guide, command_path)
        assert (ROOT / command_path).is_file()


def test_only_main_readme_is_at_root():
    assert sorted(p.name for p in ROOT.glob('README*.md')) == ['README.md']


@pytest.mark.parametrize(
    'guide',
    [
        'README.md',
        'docs/README.md',
        'docs/research-index.md',
        'docs/architecture/repository-layout.md',
        'docs/demos/README.md',
        'docs/demos/closed-loop.md',
        'docs/demos/multiview.md',
        'docs/demos/rgb.md',
        'docs/demos/timing.md',
    ],
)
def test_maintained_navigation_and_launch_paths_resolve(guide):
    path = ROOT / guide
    content = path.read_text()
    for target in re.findall(r'\]\(([^)]+)\)', content):
        if re.match(r'(?:https?://|mailto:|#|/)', target):
            continue
        assert (path.parent / target.split('#')[0]).exists(), (guide, target)
    for command_path in re.findall(r'docker (?:compose|build) -f ([\w./-]+)', content):
        assert (ROOT / command_path).is_file(), (guide, command_path)


def test_calibration_source_hashes_resolve_before_acquisition(monkeypatch, tmp_path):
    from ping_pong_sim.experiments.contact import calibrate_contact_study as study

    class ReachedAcquisition(Exception):
        pass

    def stop_before_expensive_acquisition(*args):
        raise ReachedAcquisition

    monkeypatch.chdir(ROOT)
    monkeypatch.setattr(study, 'ROOT', tmp_path)
    monkeypatch.setattr(study, 'acquire', stop_before_expensive_acquisition)
    with pytest.raises(ReachedAcquisition):
        study.main()
    assert (tmp_path / 'preregistered-targets.json').is_file()
