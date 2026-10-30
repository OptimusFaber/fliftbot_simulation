"""Guard the asset installation boundary after consolidating the packages."""
import os
from pathlib import Path
import runpy
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


def test_ros_install_contains_every_world_model_and_replay_fixture():
    previous = Path.cwd()
    try:
        os.chdir(ROOT)
        with patch('setuptools.setup') as setup:
            runpy.run_path(str(ROOT / 'setup.py'))
    finally:
        os.chdir(previous)
    metadata = setup.call_args.kwargs
    installed = {source for _, sources in metadata['data_files'] for source in sources}
    for name in ['simulation', 'data']:
        for path in (ROOT / name).rglob('*'):
            if not path.is_file() or any(part.startswith('.') or part == '__pycache__'
                                         for part in path.relative_to(ROOT).parts):
                continue
            assert str(path.relative_to(ROOT)) in installed
    assert not any('/.runtime/' in name for name in installed)
    assert all(name.startswith('fliftbot_sim') for name in metadata['packages'])
