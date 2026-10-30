from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / 'simulation' / 'models' / 'flifltbot'


def _wrapped_snippet(name: str, rate: int = 25):
    text = (MODEL / name).read_text(encoding='utf-8')
    text = text.replace('__LIDAR_RATE__', str(rate))
    text = text.replace('__LIDAR_SAMPLES__', '900')
    return ET.fromstring(f'<model>{text}</model>')


def test_dephan_optical_origin_and_scan_contract():
    root = _wrapped_snippet('lidar_top_dephan.inc.sdf')
    link = root.find("link[@name='lidar_top']")
    assert link is not None
    assert [float(x) for x in link.findtext('pose').split()[:3]] == [1.37, 0.315, 2.04]
    sensor = link.find("sensor[@name='scan_top']")
    assert sensor.findtext('update_rate') == '25'
    assert sensor.findtext('lidar/scan/horizontal/samples') == '2300'
    assert float(sensor.findtext('lidar/range/max')) == 150.0


def test_ceiling_camera_is_opposite_dephan_across_body_y_axis():
    root = ET.parse(MODEL / 'model.sdf').getroot()
    base_link = next(item for item in root.iter('link') if item.get('name') == 'base_link')
    base_pose = [float(x) for x in base_link.findtext('pose').split()]
    sensor = next(item for item in root.iter('sensor') if item.get('name') == 'camera_up')
    pose = [float(x) for x in sensor.findtext('pose').split()]
    # Sensor pose is relative to base_link; its requested model / floor height
    # is 1.275 m after the parent link's +0.10 m offset is applied.
    assert pose[:2] == [1.08, -0.281]
    assert abs(pose[2] + base_pose[2] - 1.275) < 1e-9
    assert pose[1] < 0.0 < 0.315
    assert [item.get('name') for item in root.iter('sensor')
            if item.get('type') == 'camera'] == ['camera_up']


def test_auxiliary_lidars_do_not_consume_render_cycles_by_default():
    root = ET.parse(MODEL / 'model.sdf').getroot()
    sensors = {item.get('name'): item for item in root.iter('sensor')}
    assert sensors['scan_front_left'].findtext('always_on') == 'false'
    assert sensors['scan_front_right'].findtext('always_on') == 'false'
