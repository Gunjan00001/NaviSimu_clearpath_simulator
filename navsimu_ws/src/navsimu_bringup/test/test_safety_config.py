from pathlib import Path
import math

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / "config"
REPO_ROOT = Path(__file__).resolve().parents[4]


def test_warehouse_envelope_is_set_identically_for_mapper_and_mission():
    m = yaml.safe_load((CONFIG / "mapper.yaml").read_text(encoding="utf-8"))["occupancy_mapper"][
        "ros__parameters"
    ]
    n = yaml.safe_load((CONFIG / "navsimu.yaml").read_text(encoding="utf-8"))["mission_node"][
        "ros__parameters"
    ]
    keys = ("warehouse_x_min_m", "warehouse_x_max_m", "warehouse_y_min_m", "warehouse_y_max_m")
    values = {k: n[k] for k in keys}
    for k in keys:
        assert m[k] == n[k], k
    # Warehouse dimensions read from the supplied warehouse/reference frame:
    # x in [-15.1, 15.1], y in [-25.0, 25.2] => 30.2 m x 50.2 m.
    assert values == {
        "warehouse_x_min_m": -15.1,
        "warehouse_x_max_m": 15.1,
        "warehouse_y_min_m": -25.0,
        "warehouse_y_max_m": 25.2,
    }
    assert values["warehouse_x_max_m"] - values["warehouse_x_min_m"] == pytest.approx(30.2)
    assert values["warehouse_y_max_m"] - values["warehouse_y_min_m"] == pytest.approx(50.2)
    # TEST-0140/0146 mapper obstacle persistence; no grid warping on corrections.
    assert m["log_odds_occupied_hit"] == 1.20
    assert m["free_space_margin_m"] == 0.15
    assert "correction_translation_threshold_m" not in m
    assert "correction_yaw_threshold_rad" not in m
    # Radial dead-zone/INF exclusion config is superseded by cluster-only retirement.
    assert "open_boundary_beam_fraction" not in values
    assert "dead_zones" not in values


def test_nav2_uses_our_map_and_indirect_cmd_vel():
    p = yaml.safe_load((CONFIG / "nav2_params.yaml").read_text(encoding="utf-8"))
    g = p["global_costmap"]["global_costmap"]["ros__parameters"]
    assert g["global_frame"] == "map"
    assert g["robot_base_frame"] == "base_link"
    assert g["track_unknown_space"] is True
    assert "static_layer" in g["plugins"] and "obstacle_layer" not in g["plugins"]
    # SmacPlanner2D treats the inscribed radius as lethal: 0.50 m keeps global
    # paths clear of the 0.45 m collision-monitor stop zone and shelf corners.
    assert g["robot_radius"] == 0.50
    assert g["inflation_layer"]["inflation_radius"] == 0.70
    assert g["static_layer"]["map_subscribe_transient_local"] is True
    assert g["static_layer"]["map_topic"] == "/map"
    planner = p["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["allow_unknown"] is False
    assert planner["plugin"] == "nav2_smac_planner::SmacPlanner2D"
    assert planner["max_planning_time"] == 2.0
    follow = p["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["plugin"] == "nav2_rotation_shim_controller::RotationShimController"
    assert follow["primary_controller"] == "dwb_core::DWBLocalPlanner"
    # Rotation shim rotates in place to the new path heading (avoiding the
    # DWB 180-degree PathAlign deadlock, TEST-0055) and handles the final goal
    # yaw within XY tolerance.
    assert follow["angular_dist_threshold"] == 0.785
    assert follow["forward_sampling_distance"] == 0.5
    assert follow["rotate_to_heading_angular_vel"] == 0.8
    assert follow["max_angular_accel"] == 1.0
    assert follow["closed_loop"] is False
    assert follow["rotate_to_goal_heading"] is True
    assert follow["use_path_orientations"] is False
    assert follow["max_vel_x"] == 0.5 and follow["max_vel_theta"] == 0.8
    assert follow["min_vel_x"] == 0.0 and follow["max_speed_xy"] == 0.5
    assert follow["acc_lim_x"] == 0.5 and follow["decel_lim_x"] == -0.5
    # GoalAlign is intentionally omitted: mission goal yaw faces the frontier
    # (often opposite the approach direction), and GoalAlign fought PathAlign
    # to a near-zero-velocity deadlock in TEST-0052; RotateToGoal handles the
    # final heading.
    assert set(follow["critics"]) == {
        "RotateToGoal",
        "Oscillation",
        "BaseObstacle",
        "PathAlign",
        "PathDist",
        "GoalDist",
    }
    assert "GoalAlign.scale" not in follow
    local = p["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local["rolling_window"] is True
    assert local["width"] == 6.0 and local["height"] == 6.0 and local["resolution"] == 0.05
    # Nav2 Jazzy costmap_2d declares width/height as parameter type integer;
    # a YAML float (6.0) aborts controller_server/planner_server at startup.
    assert isinstance(local["width"], int) and isinstance(local["height"], int)
    assert local["robot_radius"] == 0.45
    assert local["inflation_layer"]["inflation_radius"] == 0.55
    assert "obstacle_layer" in local["plugins"]
    assert local["obstacle_layer"]["scan"]["topic"] == "/navsimu/scan"
    assert local["obstacle_layer"]["scan"]["data_type"] == "LaserScan"


def test_whole_command_chain_is_stamped_for_clearpath_platform():
    # The Clearpath platform external twist_mux expects TwistStamped on /cmd_vel,
    # so every link of Nav2 -> twist_mux -> collision monitor -> /cmd_vel must be stamped.
    p = yaml.safe_load((CONFIG / "nav2_params.yaml").read_text(encoding="utf-8"))
    for node in ("bt_navigator", "controller_server", "behavior_server", "collision_monitor"):
        assert p[node]["ros__parameters"]["enable_stamped_cmd_vel"] is True, node
    t = yaml.safe_load((CONFIG / "twist_mux.yaml").read_text(encoding="utf-8"))["twist_mux"]["ros__parameters"]
    assert t["use_stamped"] is True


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
    p = yaml.safe_load((CONFIG / "nav2_params.yaml").read_text(encoding="utf-8"))
    standalone = yaml.safe_load((CONFIG / "collision_monitor.yaml").read_text(encoding="utf-8"))
    # Node is top-level `collision_monitor` (not nested twice) and matches the
    # section used by navigation.launch.py.
    assert "ros__parameters" in p["collision_monitor"]
    assert p["collision_monitor"] == standalone["collision_monitor"]
    c = standalone["collision_monitor"]["ros__parameters"]
    assert c["enable_stamped_cmd_vel"] is True
    assert c["cmd_vel_in_topic"] == "/navsimu/cmd_vel_mux"
    assert c["cmd_vel_out_topic"] == "/cmd_vel"
    assert c["base_frame_id"] == "base_link"
    assert c["source_timeout"] == 0.5
    scan = c["scan"]
    assert scan["type"] == "scan" and scan["topic"] == "/navsimu/scan" and scan["enabled"] is True
    assert "scan" in c["observation_sources"]

    stop = c[c["polygons"][0]]
    slow = c[c["polygons"][1]]
    assert stop["type"] == "polygon" and stop["action_type"] == "stop" and stop["enabled"] is True
    assert slow["type"] == "polygon" and slow["action_type"] == "slowdown" and slow["enabled"] is True
    assert 0.0 < slow["slowdown_ratio"] < 1.0
    stop_pts = yaml.safe_load(stop["points"])
    slow_pts = yaml.safe_load(slow["points"])
    sx = [pt[0] for pt in stop_pts]
    sy = [pt[1] for pt in stop_pts]
    lx = [pt[0] for pt in slow_pts]
    ly = [pt[1] for pt in slow_pts]
    # Baseline footprint is at least the 0.35 m radius plus 0.10 m margin on each side.
    assert max(sx) - min(sx) >= 0.9 - 1e-9 and max(sy) - min(sy) >= 0.9 - 1e-9
    assert (max(lx) - min(lx)) > (max(sx) - min(sx)) and (max(ly) - min(ly)) > (max(sy) - min(sy))
    # Stop zone is a 32-gon of radius 0.45 m (not a square whose corners reach
    # 0.636 m and trigger on obstacles the 0.5 m planner clearance allows).
    stop_r = [math.hypot(px, py) for px, py in stop_pts]
    slow_r = [math.hypot(px, py) for px, py in slow_pts]
    assert max(stop_r) <= 0.4501 and max(slow_r) <= 0.6501


def test_lifecycle_manager_is_top_level_and_lists_all_nav2_nodes():
    p = yaml.safe_load((CONFIG / "nav2_params.yaml").read_text(encoding="utf-8"))
    lm = p["lifecycle_manager_navigation"]["ros__parameters"]
    # Startup is gated on cuVSLAM TRACKING + TF + /map by nav2_startup_gate.
    assert lm["autostart"] is False
    launch = (PKG / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
    assert "nav2_startup_gate.py" in launch
    assert set(lm["node_names"]) == {
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "collision_monitor",
    }


def test_cuvslam_config_exposes_planar_constraint_switch():
    p = yaml.safe_load((CONFIG / "cuvslam.yaml").read_text(encoding="utf-8"))
    params = p["cuvslam_adapter"]["ros__parameters"]
    assert params["use_imu"] is False
    assert params["use_slam"] is True
    # Plan-localization-pose-graph production baseline: asynchronous cuVSLAM
    # SLAM (never block the adapter live), async SBA, RGB-D only, no planar
    # constraints. Pose-graph parameters are added disabled until replay proof.
    assert params["slam_sync_mode"] is False
    assert params["slam_planar_constraints"] is False
    assert params["slam_throttling_time_ms"] == 10000
    assert params["async_sba"] is False
    assert params["use_motion_model"] is True
    assert params["use_slam"] is True
    assert params["use_imu"] is False


def test_bringup_simulation_real_time_factor_cap_configured():
    p = yaml.safe_load((CONFIG / "bringup.yaml").read_text(encoding="utf-8"))
    cap = p["simulation"]["real_time_factor"]
    assert 0.0 < float(cap) <= 0.2, "RTF cap must keep 30 Hz camera below adapter throughput"


def test_cuvslam_pose_graph_parameters_parse_and_disabled_until_replay():
    p = yaml.safe_load((CONFIG / "cuvslam.yaml").read_text(encoding="utf-8"))
    params = p["cuvslam_adapter"]["ros__parameters"]
    # Enabled after Task 4 replay proof (TEST-0084/0087/0088); frozen tuneC.
    assert params["pose_graph_enabled"] is True
    assert params["wheel_odom_topic"] == "/navsimu/wheel_odom"
    assert params["pose_graph_node_spacing_m"] == 0.5
    assert params["pose_graph_node_max_dt_s"] == 1.0
    assert params["pose_graph_sigma_vo_xy"] == 0.15
    assert params["pose_graph_sigma_vo_yaw"] == 0.04
    assert params["pose_graph_sigma_wheel_xy"] == 0.005
    assert params["pose_graph_sigma_wheel_yaw"] == 0.005
    assert params["pose_graph_sigma_gyro_yaw"] == 0.00001
    assert params["pose_graph_sigma_slam_xy"] == 0.20
    assert params["pose_graph_slam_accept_xy_m"] == 0.50
    assert params["pose_graph_slam_accept_yaw_rad"] == 0.10
    assert params["pose_graph_slam_dr_xy_m"] == 0.25
    assert params["pose_graph_slam_dr_yaw_rad"] == 0.03
    assert params["pose_graph_slam_window_nodes"] == 20
    assert params["pose_graph_slam_window_xy_m"] == 0.08
    assert params["pose_graph_slam_window_yaw_rad"] == 0.05
    assert params["pose_graph_huber_delta"] == 1.5
    assert params["pose_graph_max_iterations"] == 5
    assert params["pose_graph_correction_xy_rate_mps"] == 0.15
    assert params["pose_graph_correction_yaw_rate_radps"] == 0.15
    assert params["pose_graph_max_pending_xy_m"] == 0.75
    assert params["pose_graph_max_pending_time_s"] == 5.0
    assert params["max_pending_rgb_frames"] == 4
    assert params["rgb_stride"] == 2
    # Smoother requires non-blocking cuVSLAM SLAM.
    assert params["slam_sync_mode"] is False
    assert params["use_slam"] is True
    assert params["async_sba"] is False
    assert params["use_imu"] is False


def test_single_tf_broadcaster_and_pose_graph_adapter_wiring():
    # The adapter lives in the sibling navsimu_explorer package.
    adapter = PKG.parent / "navsimu_explorer" / "navsimu_explorer" / "cuvslam_adapter.py"
    src = adapter.read_text(encoding="utf-8")
    assert src.count("TransformBroadcaster(") == 1
    assert src.count("TransformBroadcaster(self)") == 1
    assert "create_subscription(Odometry, self.wheel_odom_topic, self._on_wheel_odom" in src
    assert "PlanarPoseGraphSmoother" in src and "pose2d_from_matrix" in src
    assert "if self.pose_graph_enabled:" in src
    assert "self._smoother.current_map_pose(vo2d" in src
    # No other robot-stack python source broadcasts dynamic TF.
    for p in PKG.parent.rglob("*.py"):
        if "external" in p.parts or p == adapter or p.name.startswith("test_"):
            continue
        text = p.read_text(encoding="utf-8", errors="replace")
        assert "TransformBroadcaster(" not in text


def test_mission_planner_anti_stall_goal_churn_parameters():
    n = yaml.safe_load((CONFIG / "navsimu.yaml").read_text(encoding="utf-8"))["mission_node"][
        "ros__parameters"
    ]
    # TEST-0124 diag18 coverage fix: suppress repeated marginal/invalid goals
    # and avoid preempting productive long-range goals.
    assert n["blacklist_radius_m"] == 1.0
    assert n["switch_margin"] == 1.25
    assert n["switch_confirmations"] == 3
    assert n["viewpoint_clearance_buffer_m"] == 0.25
    assert n["travel_weight"] == 0.20
    # Clearance, path, safety and timeout semantics stay unchanged.
    assert n["robot_radius_m"] == 0.35
    assert n["safety_margin_m"] == 0.25
    assert n["preferred_clearance_m"] == 0.80
    assert n["goal_timeout_s"] == 75.0
    assert n["stall_timeout_s"] == 25.0
    assert n["stall_progress_m"] == 0.5
    # TEST-0145: bounded cleanup safety net (was 1 cell / 0.1 m2).
    assert n["main_min_cluster_cells"] == 3
    assert n["cleanup_min_cluster_cells"] == 3
    assert n["main_min_gain_m2"] == 0.5
    assert n["cleanup_min_gain_m2"] == 1.5
    # TEST-0142: obstacle-halo/speckle unknown sealing for frontier termination.
    assert n["frontier_halo_radius_m"] == 0.30
    assert n["min_unknown_component_cells"] == 5


def test_occupancy_mapper_never_warps_the_fixed_map_grid_on_corrections():
    # TEST-0146: diag24/25/26 grid warps on map->odom corrections shifted
    # previously accurate map content away from the fixed map frame and
    # destroyed coverage after correction bursts despite low ATE. Scans must
    # be inserted directly at the live map->scan TF.
    src = (REPO_ROOT / "navsimu_ws" / "src" / "navsimu_explorer" / "navsimu_explorer"
           / "occupancy_mapper.py").read_text(encoding="utf-8")
    assert "apply_correction" not in src
    assert "CorrectionTracker" not in src
    assert "stabilized_map_to_scan" not in src
    assert "_planar_xyyaw(map_to_scan)" in src
