"""Run either original inspection profile on a private Gazebo Harmonic simulation."""
from pathlib import Path
import os

import yaml
from ament_index_python.packages import get_package_share_path as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown, TimerAction)
from launch.launch_description_sources import FrontendLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    profile = get("profile")
    cargo = profile == "cargo"
    robot = "rmf_owl" if cargo else "rmf_obelix"
    scene = "cosmos" if cargo else "default"
    root = Path(get("assets")).resolve()
    world = root / f"{profile}.sdf"
    model = root / f"{robot}.sdf"
    settings = root / f"{profile}.yaml"
    for path in (world, model, settings):
        if not path.is_file():
            raise RuntimeError(f"Missing {path}. Run GBPlanner3 ci/inspection/prepare.py first.")
    bringup = share("robot_sim_bringup")
    config = share("gbplanner") / "config/uav" / ("gz/active_cam_inspection" if cargo else "gzc/bwt_inspection")
    pci = yaml.safe_load((config / "planner_control_interface_sim_config.yaml").read_text())
    params = yaml.safe_load(settings.read_text())["uav_controller"]["ros__parameters"]
    args = ["-r", "-v 1", str(world)]
    if get("gui") != "true":
        args.insert(1, "-s")
    resources = [str(share(p) / "models") for p in ("uav_simulator", "subt_cave_sim", "gz_sim_worlds")]
    if os.environ.get("GZ_SIM_RESOURCE_PATH"):
        resources.append(os.environ["GZ_SIM_RESOURCE_PATH"])
    odom = f"/{robot}/odometry"
    lidar = f"/{robot}/lidar/points"
    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.pathsep.join(resources)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share("ros_gz_sim") / "launch/gz_sim.launch.py")),
            launch_arguments={"gz_args": " ".join(args), "on_exit_shutdown": "true"}.items()),
        TimerAction(period=1.5, actions=[IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(str(bringup / "launch/sim/uav/spawn_uav.launch.xml")),
            launch_arguments={"uav_name": robot, "sim_name": scene, "model": str(model),
                              "controller_config": str(settings), "control_source": "autonomous",
                              "x": "0.0", "y": "-5.0" if cargo else "0.0", "z": "1.5" if cargo else "0.5",
                              "use_robot_model": "false"}.items())]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share("gbplanner") / "launch/inspection.launch.py")),
            launch_arguments={"profile": profile, "odometry": odom, "pointcloud": lidar,
                              "use_sim_time": "true"}.items()),
        Node(package="pci_general", executable="pci_general_ros_node", name="pci_general",
             output="screen", on_exit=Shutdown(reason="PCI exited"),
             parameters=[{"use_sim_time": True, "camera_pitch_control": cargo,
                          # A single Cargo inspection can exceed 100 poses.
                          "tracking_timeout": float(get("tracking_timeout")),
                          "path_progression_pitch_thr": pci["path_progression_pitch_thr"],
                          "init_motion": pci["init_motion"], "integrated_cloud_frame": f"{robot}/laser_link/laser",
                          "goal_speed_tolerance": 0.10, "tilt_limit_rad": params["tilt_limit_rad"],
                          "goal_tolerance": params["goal_tolerance"], "goal_yaw_tolerance": params["goal_yaw_tolerance"],
                          "odometry_timeout": params["odometry_timeout"]}],
             remappings=[("odometry", odom), ("controller/ready", f"/{robot}/controller/ready"),
                         ("cam_pitch", "/camera_joint_pitch_state"), ("planner_server", "/gbplanner_ros"),
                         ("planner_homing_server", "/gbplanner_ros_homing")]),
    ]
    if cargo:
        depth = "/world/cosmos/model/rmf_owl/link/camera_link/sensor/depth_camera_front"
        actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="cargo_camera",
            arguments=["/rotatable_camera_pitch@std_msgs/msg/Float64]gz.msgs.Double",
                       "/rotatable_camera_pitch_state@sensor_msgs/msg/JointState[gz.msgs.Model",
                       depth + "/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
                       depth + "/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                       depth + "/depth_image/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked"],
            remappings=[("/rotatable_camera_pitch", "/camera_joint_pitch"),
                        ("/rotatable_camera_pitch_state", "/camera_joint_pitch_state"),
                        (depth + "/depth_image", "/rmf_owl/front/depth_image"),
                        (depth + "/camera_info", "/rmf_owl/front/camera_info"),
                        (depth + "/depth_image/points", "/rmf_owl/front/depth_points")]))
    if get("rviz") == "true":
        actions.extend([
            Node(package="robot_sim_bringup", executable="normalize_visualization_markers.py"),
            Node(package="rviz2", executable="rviz2", arguments=["-d", str(root / f"{profile}.rviz")],
                 parameters=[{"use_sim_time": True}])])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", choices=["cargo", "bwt"], default_value="cargo"),
        DeclareLaunchArgument("assets", description="Directory generated by ci/inspection/prepare.py"),
        DeclareLaunchArgument("tracking_timeout", default_value="360.0",
                              description="Wall seconds allowed per complete route in simulation"),
        DeclareLaunchArgument("rviz", choices=["true", "false"], default_value="false"),
        DeclareLaunchArgument("gui", choices=["true", "false"], default_value="false"),
        OpaqueFunction(function=setup),
    ])
