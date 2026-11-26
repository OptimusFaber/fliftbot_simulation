from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MAPS_ROOT = PACKAGE_ROOT / "simulation" / "maps"


def _metadata(path: Path) -> dict[str, str]:
    result = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if ":" in line and not line.lstrip().startswith("#"):
            key, value = line.split(":", 1)
            result[key.strip()] = value.strip()
    return result


def test_canonical_map_catalog_is_complete():
    expected = {"warehouse", "room", "bs", "tver_agro", "test_polygon"}
    actual = {path.name for path in MAPS_ROOT.iterdir() if path.is_dir()}
    assert actual == expected

    for map_id in expected:
        directory = MAPS_ROOT / map_id
        metadata = _metadata(directory / "manifest.yaml")
        assert metadata["id"] == map_id
        assert metadata["world"] == "world.sdf"
        ET.parse(directory / metadata["world"])


def test_main_and_test_kinds():
    assert _metadata(MAPS_ROOT / "warehouse" / "manifest.yaml")["kind"] == "main"
    assert _metadata(MAPS_ROOT / "room" / "manifest.yaml")["kind"] == "main"
    assert _metadata(MAPS_ROOT / "bs" / "manifest.yaml")["kind"] == "main"
    assert _metadata(MAPS_ROOT / "tver_agro" / "manifest.yaml")["kind"] == "main"
    assert _metadata(MAPS_ROOT / "test_polygon" / "manifest.yaml")["kind"] == "test"


def test_bs_markers_follow_assignment_codes_positions_and_label_heights():
    assignment_path = PACKAGE_ROOT / "simulation/config/bs_markers.yaml"
    rows = yaml.safe_load(assignment_path.read_text(encoding="utf-8"))["assignment"]
    expected = {}
    for row in rows:
        label = str(row.get("marker_label", ""))
        if label.startswith("extra"):
            continue
        bs_cfg = yaml.safe_load((PACKAGE_ROOT / "simulation/config/bs.json").read_text(encoding="utf-8"))
        default_ceiling_z = float((bs_cfg.get("ceiling_markers") or {}).get("z", 7.08))
        height = float(row.get("height_m", default_ceiling_z))
        expected[f'ceiling_marker_{int(row["index"]):03}_{int(row["code"])}'] = (
            float(row["x"]) / 100.0,
            float(row["y"]) / 100.0,
            height,
            float(row["flag"]),
        )

    assert len(expected) == 155
    for world_name in ("world.sdf", "empty.sdf"):
        root = ET.parse(MAPS_ROOT / "bs" / world_name).getroot()
        found = {}
        for model in root.findall(".//model"):
            name = model.get("name", "")
            if not name.startswith("ceiling_marker_"):
                continue
            pose = [float(value) for value in model.findtext("pose").split()]
            visual = model.find('./link/visual[@name="marker_visual"]')
            visual_pose = [float(value) for value in visual.findtext("pose").split()]
            size = [float(value) for value in visual.findtext("geometry/plane/size").split()]
            found[name] = (pose[0], pose[1], visual_pose[2], size[0])

        assert found.keys() == expected.keys()
        for name, wanted in expected.items():
            # SDF numeric serialization uses five decimal places.
            assert all(abs(a - b) <= 5.1e-6 for a, b in zip(found[name], wanted))
