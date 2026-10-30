#!/usr/bin/env python3
"""Static validators for the BS visual-batching staging pipeline.

The validator intentionally compares collision XML semantically, so generator
pretty-printing cannot hide a physics change.  It does not start Gazebo.
"""
import argparse
import hashlib
import json
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def tag(element):
    return element.tag.rsplit('}', 1)[-1]


def canonical(element):
    attrs = ''.join(f' {key}={value!r}' for key, value in sorted(element.attrib.items()))
    text = ' '.join((element.text or '').split())
    children = ''.join(canonical(child) for child in list(element))
    return f'<{tag(element)}{attrs}>{text}{children}</{tag(element)}>'


def collision_digest(path):
    root = ET.parse(path).getroot()
    values = [canonical(element) for element in root.iter() if tag(element) == 'collision']
    payload = '\n'.join(values).encode()
    return len(values), hashlib.sha256(payload).hexdigest()


def validate_sdf(path):
    result = subprocess.run(['ign', 'sdf', '-k', str(path)],
                            capture_output=True, text=True)
    if result.returncode:
        raise AssertionError(f'ign sdf -k failed for {path}: {result.stderr.strip()}')


def child(element, name):
    return next((item for item in element if tag(item) == name), None)


def validate_collada(path):
    root = ET.parse(path).getroot()
    ids = [element.get('id') for element in root.iter() if element.get('id')]
    if len(ids) != len(set(ids)):
        raise AssertionError(f'duplicate XML id in {path}')
    geometries = [element for element in root.iter() if tag(element) == 'geometry']
    if not geometries:
        raise AssertionError(f'no geometry in {path}')
    triangle_count = 0
    for geometry in geometries:
        mesh = child(geometry, 'mesh')
        if mesh is None:
            continue
        sources = {source.get('id'): source for source in mesh if tag(source) == 'source'}
        vertices = {vertices.get('id'): vertices for vertices in mesh if tag(vertices) == 'vertices'}
        triangles = [element for element in mesh if tag(element) == 'triangles']
        if not triangles:
            raise AssertionError(f'geometry without triangles in {path}')
        for tri in triangles:
            count = int(tri.get('count', '0'))
            if count <= 0:
                raise AssertionError(f'zero triangles in {path}')
            inputs = [element for element in tri if tag(element) == 'input']
            stride = max(int(element.get('offset', '0')) for element in inputs) + 1
            values = list(map(int, (child(tri, 'p').text or '').split()))
            if len(values) != count * 3 * stride:
                raise AssertionError(f'bad index length in {path}')
            for element in inputs:
                source_id = element.get('source', '').lstrip('#')
                if element.get('semantic') == 'VERTEX':
                    vertex_node = vertices.get(source_id)
                    if vertex_node is None:
                        raise AssertionError(f'missing vertices source in {path}')
                    position = next((item for item in vertex_node
                                     if item.get('semantic') == 'POSITION'), None)
                    source_id = (position.get('source', '').lstrip('#')
                                 if position is not None else '')
                source = sources.get(source_id)
                if source is None:
                    raise AssertionError(f'missing source {source_id} in {path}')
                accessor = child(child(source, 'technique_common'), 'accessor')
                limit = int(accessor.get('count', '0')) if accessor is not None else 0
                offset = int(element.get('offset', '0'))
                for base in range(offset, len(values), stride):
                    index = values[base]
                    if index < 0 or index >= limit:
                        raise AssertionError(f'index {index} outside {limit} in {path}')
            triangle_count += count
    if triangle_count <= 0:
        raise AssertionError(f'no nonzero submesh triangles in {path}')
    return triangle_count


def validate_world(path, mesh_dir):
    validate_sdf(path)
    root = ET.parse(path).getroot()
    meshes = []
    for uri in root.iter():
        if tag(uri) == 'uri' and (uri.text or '').startswith('model://bs_assets/meshes/'):
            meshes.append(mesh_dir / (uri.text or '').rsplit('/', 1)[-1])
    if len(meshes) != len(set(meshes)):
        # Repeated references are expected; validate each unique asset once.
        meshes = sorted(set(meshes))
    dae_triangles = {str(path): validate_collada(path) for path in meshes}
    return {'mesh_files': len(meshes), 'mesh_triangles': dae_triangles}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--before', type=Path)
    parser.add_argument('--after', type=Path, required=True)
    parser.add_argument('--mesh-dir', type=Path, required=True)
    args = parser.parse_args()
    after_count, after_hash = collision_digest(args.after)
    report = {
        'after': str(args.after),
        'collision_count_after': after_count,
        'collision_sha256_after': after_hash,
        'world_after': validate_world(args.after, args.mesh_dir),
    }
    if args.before:
        before_count, before_hash = collision_digest(args.before)
        if (before_count, before_hash) != (after_count, after_hash):
            raise AssertionError(
                f'collision changed: before=({before_count}, {before_hash}) '
                f'after=({after_count}, {after_hash})')
        report.update({'before': str(args.before), 'collision_count_before': before_count,
                       'collision_sha256_before': before_hash,
                       'collision_unchanged': True})
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == '__main__':
    try:
        main()
    except (AssertionError, ET.ParseError, OSError, subprocess.SubprocessError) as exc:
        print(f'validation failed: {exc}', file=sys.stderr)
        raise SystemExit(1)
