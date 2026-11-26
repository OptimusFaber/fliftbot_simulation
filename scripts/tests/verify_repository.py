#!/usr/bin/env python3
"""Validate the portable simulation catalog without ROS, Gazebo or sibling repos."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / 'simulation/models'
EXCLUDED = {'.git', '__pycache__', '.pytest_cache', '.runtime', 'build', 'install',
            'log', 'third_party', '.venv', '.mypy_cache', '.ruff_cache'}


def repository_files():
    # Do not traverse Git internals, caches or downloaded optional software.
    import os
    for directory, subdirs, files in os.walk(ROOT):
        subdirs[:] = [name for name in subdirs if name not in EXCLUDED]
        for name in files:
            yield Path(directory) / name


def catalogs():
    maps = sorted((ROOT / 'simulation/maps').glob('*/manifest.yaml'))
    assert {p.parent.name for p in maps} == {'warehouse', 'room', 'bs', 'tver_agro', 'test_polygon'}
    for path in maps:
        data = yaml.safe_load(path.read_text())
        assert data['id'] == path.parent.name, path
        assert (path.parent / data['world']).is_file(), path
        print(f"Map: {data['id']} ({data['kind']}) -> {path.parent.name}/{data['world']}")
    for path in sorted((ROOT / 'simulation/experiments/worlds').glob('*.sdf')):
        print(f'Calibration: {path.stem}')


def check_uri(uri, source):
    uri = uri.strip()
    if uri.startswith('model://'):
        target = MODELS / uri.removeprefix('model://')
    elif uri.startswith(('http:', 'https:', 'file:')) or Path(uri).is_absolute():
        raise AssertionError(f'Non-portable resource {uri} in {source}')
    else:
        target = source.parent / uri
    assert target.exists(), f'Missing {uri} in {source.relative_to(ROOT)}'
    assert target.resolve().is_relative_to(ROOT), f'External resource: {target}'


def verify():
    catalogs()
    files = list(repository_files())
    for path in files:
        assert path.stat().st_size < 100 * 1024 * 1024, f'GitHub size limit: {path}'
        assert not path.is_symlink() or path.resolve().is_relative_to(ROOT), path
        if path.suffix == '.py':
            ast.parse(path.read_text(), filename=str(path))
        elif path.suffix == '.sh':
            subprocess.run(['bash', '-n', str(path)], check=True)
    sdf_files = [p for p in files if p.suffix == '.sdf' and
                 not {'legacy', 'snapshots'}.intersection(p.relative_to(MODELS).parts
                     if p.is_relative_to(MODELS) else ())]
    for path in sdf_files:
        text = path.read_text()
        if path.name.endswith('.inc.sdf'):
            text = '<model>' + text + '</model>'
        tree = ET.fromstring(text)
        for element in tree.iter():
            if element.tag in {'uri', 'albedo_map', 'normal_map', 'roughness_map', 'metalness_map'}:
                if element.text and element.text.strip():
                    check_uri(element.text, path)
    for path in files:
        if path.suffix != '.dae':
            continue
        tree = ET.parse(path)
        for element in tree.findall('.//{*}image/{*}init_from'):
            check_uri(element.text, path)
    manifest = json.loads((ROOT / 'simulation/assets.sha256.json').read_text())
    for name, expected in manifest.items():
        path = ROOT / name
        assert path.is_file(), f'Lost asset: {name}'
        assert hashlib.sha256(path.read_bytes()).hexdigest() == expected, f'Changed asset: {name}'
    # Core Python must never import the former shared mapping ROS package.
    for path in (ROOT / 'src').rglob('*.py'):
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.ImportFrom):
                assert not (node.module or '').startswith('flifltbot'), path
            elif isinstance(node, ast.Import):
                assert all(not name.name.startswith('flifltbot') for name in node.names), path
    print(f'OK: {len(manifest)} asset checksums, {len(sdf_files)} SDF files, '
          f'{len(files)} repository files; resources are local.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', action='store_true')
    args = parser.parse_args()
    if args.maps:
        catalogs()
    else:
        verify()
