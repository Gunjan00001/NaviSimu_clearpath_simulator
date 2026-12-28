"""Pure-logic checks for the bring-up sensor overlay (no ROS/Gazebo needed)."""

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
SCRIPT = PKG / "scripts" / "attach_overlay.py"

_spec = importlib.util.spec_from_file_location("attach_overlay", SCRIPT)
attach_overlay = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(attach_overlay)

BASE_XACRO = (
    '<?xml version="1.0"?>\n'
    '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="j100">\n'
    '  <xacro:include filename="$(find clearpath_platform_description)/urdf/j100/j100.urdf.xacro"/>\n'
    '  <xacro:intel_realsense name="camera_0" parent_link="front_0_mount" update_rate="30" image_height="480" image_width="640" model="d435">\n'
    '    <xacro:insert_block name="origin"/>\n'
    '  </xacro:intel_realsense>\n'
    '  <gazebo reference="imu_0_link">\n'
    '    <sensor type="imu" name="imu_0">\n'
    '      <topic>/sensors/imu_0/data_raw</topic>\n'
    '    </sensor>\n'
    '  </gazebo>\n'
    '</robot>\n'
)


def _cfg():
    return yaml.safe_load((PKG / "config" / "bringup.yaml").read_text(encoding="utf-8"))


def test_overlay_adds_contract_sensors_and_is_idempotent():
    once = attach_overlay.apply_overlay(BASE_XACRO, _cfg())
    twice = attach_overlay.apply_overlay(once, _cfg())
    assert once == twice
    assert once.count(attach_overlay.BEGIN) == 1
    assert "imu_0" in once  # upstream sensor block preserved
    # Camera xacro update_rate follows overlay.camera.update_rate_hz (30 Hz here).
    assert 'name="camera_0"' in once and 'update_rate="30"' in once
    cfg15 = _cfg()
    cfg15['overlay']['camera']['update_rate_hz'] = 15.0
    assert 'update_rate="15"' in attach_overlay.apply_overlay(BASE_XACRO, cfg15)

    root = ET.fromstring(once)
    by_ref = {}
    for child in root:
        if child.tag == "gazebo":
            sensor = child.find("sensor")
            if sensor is not None:
                by_ref.setdefault(child.attrib.get("reference"), []).append(sensor)

    lidar = [s for s in by_ref["lidar2d_0_laser"] if s.attrib["name"] == "navsimu_lidar2d_360"][0]
    assert lidar.attrib["type"] == "gpu_lidar"
    assert float(lidar.find("update_rate").text) == 10.0
    assert int(lidar.find("lidar/scan/horizontal/samples").text) == 720
    assert lidar.find("topic").text == "/navsimu/scan_gz"
    assert lidar.find("gz_frame_id").text == "lidar2d_0_laser"
    assert float(lidar.find("lidar/range/max").text) >= 12.0

    imu = [s for s in by_ref["imu_0_link"] if s.attrib["name"] == "navsimu_imu"][0]
    assert imu.attrib["type"] == "imu"
    assert float(imu.find("update_rate").text) == 100.0
    assert imu.find("topic").text == "/navsimu/imu_gz"
    assert imu.find("gz_frame_id").text == "imu_0_link"

    # Contact sensor on base_link references the lumped chassis/post/camera
    # collision bodies from the regenerated post-mount SDF (TEST-0094).
    base_contact = [s for s in by_ref["base_link"] if s.attrib.get("type") == "contact"][0]
    assert [c.text for c in base_contact.findall("contact/collision")] == [
        "base_link_fixed_joint_lump__chassis_link_collision",
        "base_link_fixed_joint_lump__post_0_link_collision_1",
        "base_link_fixed_joint_lump__camera_0_link_collision_2",
        "base_link_fixed_joint_lump__post_1_link_collision_3",
    ]
    assert base_contact.find("contact/topic").text == "/navsimu/contacts_gz"

    # Wheel contact sensors cover shelf/wall hits that happen at wheel height.
    for link in (
        "front_left_wheel_link",
        "front_right_wheel_link",
        "rear_left_wheel_link",
        "rear_right_wheel_link",
    ):
        contact = [s for s in by_ref[link] if s.attrib.get("type") == "contact"][0]
        assert [c.text for c in contact.findall("contact/collision")] == [f"{link}_collision"]
        assert contact.find("contact/topic").text == "/navsimu/contacts_gz"

    # Fixed joints must not be preserved: base_link has no inertial block and
    # would disappear from the SDF model (verified with gz sdf conversion).
    assert not any(g.find("preserveFixedJoint") is not None for g in root.findall("gazebo"))


def test_overlay_rejects_description_without_robot_close_tag():
    with pytest.raises(ValueError):
        attach_overlay.apply_overlay("<robot></notrobot>", _cfg())
