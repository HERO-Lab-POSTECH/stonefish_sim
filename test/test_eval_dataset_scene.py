"""Gates for the evaluation-dataset scene (krit, 2026-12-08).

What would silently corrupt an evaluation dataset if it drifted:

* the stereo pairing that makes the bridge fill the right camera's Tx, and the
  rectified-pair geometry the bridge assumes (same orientation, offset on one axis);
* the sensor noise taken from the real-sensor specifications (a later edit back to
  the old near-zero values would make dead reckoning look perfect again);
* the known objects staying inside the 15 m x 15 m evaluation area, apart;
* the ground-truth volumes of the parametric shapes.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
DESC = ROOT / "stonefish_description"
ROBOT = DESC / "data/robots/bluerov2/bluerov2.scn"
WORLD = DESC / "data/worlds/world_eval.scn"
EVAL_X, EVAL_Y = (-7.5, 7.5), (3.0, 18.0)


def _floats(text):
    return [float(v) for v in text.split()]


def _sensor(root, name):
    found = [s for s in root.iter("sensor") if s.get("name") == name]
    assert len(found) == 1, f"sensor {name!r}: {len(found)} definitions"
    return found[0]


def test_right_camera_names_its_stereo_reference_and_pair_is_rectified():
    root = ET.parse(ROBOT).getroot()
    left, right = _sensor(root, "camera_left"), _sensor(root, "camera_right")
    assert right.find("ros_publisher").get("stereo_reference") == "camera_left"
    lo, ro = left.find("origin"), right.find("origin")
    assert _floats(lo.get("rpy")) == _floats(ro.get("rpy")), "bridge leaves CameraInfo R identity"
    dl, dr = _floats(lo.get("xyz")), _floats(ro.get("xyz"))
    assert dl[0] == dr[0] and dl[2] == dr[2], "baseline must lie on one body axis"
    assert abs((dr[1] - dl[1]) - 0.12) < 1e-9


def test_sensor_noise_follows_the_documented_specs():
    root = ET.parse(ROBOT).getroot()
    imu = _sensor(root, "imu_filter").find("noise")
    assert _floats(imu.get("angle")) == pytest.approx(
        [math.radians(0.2), math.radians(0.2), math.radians(0.25)], abs=1e-7)
    assert float(imu.get("yaw_drift")) == pytest.approx(math.radians(0.5) / 3600.0, rel=1e-3)
    dvl = _sensor(root, "dvl").find("noise")
    assert float(dvl.get("velocity_percent")) == pytest.approx(0.2)
    press = _sensor(root, "pressure").find("noise")
    assert float(press.get("pressure")) == pytest.approx(0.0002 * 30e5)


def _eval_objects():
    return [s for s in ET.parse(WORLD).getroot().findall("static") if s.get("name", "").startswith("eval_")]


def test_known_objects_are_inside_the_eval_area_and_apart():
    objs = _eval_objects()
    assert len(objs) >= 6
    xy = []
    for s in objs:
        x, y, _ = _floats(s.find("world_transform").get("xyz"))
        assert EVAL_X[0] <= x <= EVAL_X[1] and EVAL_Y[0] <= y <= EVAL_Y[1], s.get("name")
        assert s.find("segmentation") is not None, s.get("name")
        xy.append((x, y))
    for i in range(len(xy)):
        for j in range(i + 1, len(xy)):
            assert math.dist(xy[i], xy[j]) > 2.0, (objs[i].get("name"), objs[j].get("name"))


def test_ground_truth_volumes_of_parametric_shapes(load_module):
    pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    gt = load_module("tools/eval_dataset/ground_truth.py", "eval_ground_truth")
    cases = [
        ('<static type="box"><dimensions xyz="2.0 1.0 0.5"/></static>', 1.0),
        ('<static type="cylinder"><dimensions radius="0.5" height="2.0"/></static>', math.pi * 0.5),
        ('<static type="sphere"><dimensions radius="0.6"/></static>', 4.0 / 3.0 * math.pi * 0.216),
    ]
    for xml, volume in cases:
        _, v, method, inside, _ = gt.object_local(ET.fromstring(xml), str(DESC))
        assert method == "exact" and v == pytest.approx(volume)
    rz = gt.rpy_matrix(0.0, 0.0, math.pi / 2)
    assert rz @ [1.0, 0.0, 0.0] == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)
