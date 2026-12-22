from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / "config"


def test_nav2_uses_our_map_and_indirect_cmd_vel():
    p = yaml.safe_load((CONFIG / "nav2_params.yaml").read_text(encoding="utf-8"))
    g = p["global_costmap"]["global_costmap"]["ros__parameters"]
    assert g["global_frame"] == "map"
    assert g["robot_base_frame"] == "base_link"
    assert g["track_unknown_space"] is True
    assert "static_layer" in g["plugins"] and "obstacle_layer" not in g["plugins"]
    assert g["static_layer"]["map_subscribe_transient_local"] is True
    planner = p["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["allow_unknown"] is False
    follow = p["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["plugin"] == "dwb_core::DWBLocalPlanner"
    assert follow["max_vel_x"] == 0.5 and follow["max_vel_theta"] == 0.8
    local = p["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local["rolling_window"] is True
    assert local["width"] == 6.0 and local["height"] == 6.0 and local["resolution"] == 0.05
    assert "obstacle_layer" in local["plugins"]
    assert local["obstacle_layer"]["scan"]["topic"] == "/navsimu/scan"
    assert local["obstacle_layer"]["scan"]["data_type"] == "LaserScan"


def test_twist_mux_priorities_inputs_and_output_remap():
    t = yaml.safe_load((CONFIG / "twist_mux.yaml").read_text(encoding="utf-8"))["twist_mux"]["ros__parameters"]
    assert t["topics"]["recovery"]["priority"] == 10 and t["topics"]["recovery"]["timeout"] == 0.2
    assert t["topics"]["navigation"]["priority"] == 1 and t["topics"]["navigation"]["timeout"] == 0.5
    assert t["topics"]["recovery"]["topic"] == "/navsimu/cmd_vel_recovery"
    assert t["topics"]["navigation"]["topic"] == "/navsimu/cmd_vel_nav"
    launch = (PKG / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
    assert "cmd_vel_out" in launch and "/navsimu/cmd_vel_mux" in launch
    assert "cmd_vel_nav" in launch


def test_collision_monitor_chain_and_zones():
    c = yaml.safe_load((CONFIG / "collision_monitor.yaml").read_text(encoding="utf-8"))["collision_monitor"][
        "ros__parameters"
    ]
    assert c["cmd_vel_in_topic"] == "/navsimu/cmd_vel_mux"
    assert c["cmd_vel_out_topic"] == "/cmd_vel"
    assert c["base_frame_id"] == "base_link"
    assert c["source_timeout"] == 0.5
    scan = c["scan"]
    assert scan["type"] == "scan" and scan["topic"] == "/navsimu/scan" and scan["enabled"] is True

    stop = c[c["polygons"][0]]
    slow = c[c["polygons"][1]]
    assert stop["type"] == "polygon" and stop["action_type"] == "stop" and stop["enabled"] is True
    assert slow["type"] == "polygon" and slow["action_type"] == "slowdown" and slow["enabled"] is True
    stop_pts = yaml.safe_load(stop["points"])
    slow_pts = yaml.safe_load(slow["points"])
    sx = [pt[0] for pt in stop_pts]
    sy = [pt[1] for pt in stop_pts]
    lx = [pt[0] for pt in slow_pts]
    ly = [pt[1] for pt in slow_pts]
    # Baseline footprint is at least the 0.35 m radius plus 0.10 m margin on each side.
    assert max(sx) - min(sx) >= 0.9 - 1e-9 and max(sy) - min(sy) >= 0.9 - 1e-9
    assert (max(lx) - min(lx)) > (max(sx) - min(sx)) and (max(ly) - min(ly)) > (max(sy) - min(sy))
