"""Guard tests for the sensor mounts on the Clearpath J100 top deck."""

from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / "config"


def _robot_config():
    return yaml.safe_load((CONFIG / "robot.yaml").read_text(encoding="utf-8"))


def test_camera_and_lidar_are_flush_on_deck_mounts():
    cfg = _robot_config()
    cameras = cfg["sensors"]["camera"]
    lidars = cfg["sensors"]["lidar2d"]

    cam = cameras[0]
    assert cam["model"] == "intel_realsense"
    assert cam["parent"] == "front_0_mount"
    assert [float(v) for v in cam["xyz"]] == [0.0, 0.0, 0.0]
    assert [float(v) for v in cam["rpy"]] == [0.0, 0.0, 0.0]

    lidar = lidars[0]
    assert lidar["model"] == "hokuyo_ust"
    assert lidar["parent"] == "default_mount"
    assert [float(v) for v in lidar["xyz"]] == [0.0, 0.0, 0.0]
    assert [float(v) for v in lidar["rpy"]] == [0.0, 0.0, 0.0]


def test_single_camera_and_lidar_and_no_floating_offsets():
    cfg = _robot_config()
    cameras = cfg["sensors"]["camera"]
    lidars = cfg["sensors"]["lidar2d"]
    assert len(cameras) == 1
    assert len(lidars) == 1
    # The old free-floating z offsets (camera 0.20 m, LiDAR 0.25 m) are removed;
    # default_mount/front_0_mount already sit at the J100 top deck (z=0.184 m).
    assert float(cameras[0]["xyz"][2]) == 0.0
    assert float(lidars[0]["xyz"][2]) == 0.0
