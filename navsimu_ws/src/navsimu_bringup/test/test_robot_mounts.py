"""Guard tests for the sensor mounts on the Clearpath J100."""

from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / "config"


def _robot_config():
    return yaml.safe_load((CONFIG / "robot.yaml").read_text(encoding="utf-8"))


def test_camera_and_lidar_use_real_posts_with_zero_sensor_offsets():
    cfg = _robot_config()
    posts = cfg["mounts"]["post"]
    assert len(posts) == 2
    # Clearpath `post` mount 0/1 generate post_0_mount/post_1_mount tops raised
    # by their real post heights; sensors sit at zero offset on those mount tops.
    assert posts[0]["model"] == "single"
    assert posts[0]["parent"] == "front_0_mount"
    assert [float(v) for v in posts[0]["xyz"]] == [0.0, 0.0, 0.0]
    assert [float(v) for v in posts[0]["rpy"]] == [0.0, 0.0, 0.0]
    assert float(posts[0]["height"]) == 0.20
    assert posts[1]["model"] == "single"
    assert posts[1]["parent"] == "default_mount"
    assert [float(v) for v in posts[1]["xyz"]] == [0.0, 0.0, 0.0]
    assert [float(v) for v in posts[1]["rpy"]] == [0.0, 0.0, 0.0]
    assert float(posts[1]["height"]) == 0.25

    cam = cfg["sensors"]["camera"][0]
    assert cam["model"] == "intel_realsense"
    assert cam["parent"] == "post_0_mount"
    assert [float(v) for v in cam["xyz"]] == [0.0, 0.0, 0.0]
    assert [float(v) for v in cam["rpy"]] == [0.0, 0.0, 0.0]

    lidar = cfg["sensors"]["lidar2d"][0]
    assert lidar["model"] == "hokuyo_ust"
    assert lidar["parent"] == "post_1_mount"
    assert [float(v) for v in lidar["xyz"]] == [0.0, 0.0, 0.0]
    assert [float(v) for v in lidar["rpy"]] == [0.0, 0.0, 0.0]


def test_single_camera_and_lidar_and_no_raw_floating_offsets():
    cfg = _robot_config()
    cameras = cfg["sensors"]["camera"]
    lidars = cfg["sensors"]["lidar2d"]
    assert len(cameras) == 1
    assert len(lidars) == 1
    # Both sensors use zero xyz on real Clearpath post mounts; the old raw
    # free-floating offsets (camera 0.20 m, LiDAR 0.25 m on yaml sensors) stay gone.
    assert float(cameras[0]["xyz"][2]) == 0.0
    assert float(lidars[0]["xyz"][2]) == 0.0
    assert len(cfg["mounts"]["post"]) == 2
