"""Launch the docker/main Owl simulation with native Jazzy planning and PCI."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = lambda package: Path(get_package_share_directory(package))
    bringup = share("robot_sim_bringup")
    owl = bringup / "config/gbplanner/uav/rmf_owl"
    pci = yaml.safe_load((owl / "planner_control_interface_config.yaml").read_text())
    controller = yaml.safe_load((bringup / "config/sim/uav/uav_controller.yaml").read_text())
    settings = controller["uav_controller"]["ros__parameters"]
    sim = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(str(bringup / "launch/sim/uav/uav_sim.launch.xml")),
        launch_arguments={
            "uav_name": "rmf_owl",
            "start_gz_gui": LaunchConfiguration("gui"),
            "start_rviz": LaunchConfiguration("rviz"),
            "control_source": "autonomous",
        }.items(),
        condition=IfCondition(LaunchConfiguration("start_sim")),
    )
    odometry = ("odometry", LaunchConfiguration("odometry_topic"))
    planner = Node(
        package="gbplanner", executable="gbplanner_node", name="gbplanner", output="screen",
        parameters=[
            str(share("gbplanner") / "config/ros2/rmf_owl.yaml"),
            str(share("map_manager") / "config/rmf_owl_tsdf.yaml"),
            {"use_sim_time": True, "behavior_tree_path": str(owl / "bt_xml/main_tree.xml"),
             "FreeFrustumParams.OS064Free.frame_id": "rmf_owl/laser_link/laser",
             "PlanningParams.freespace_cloud_enable": True, "integrator_threads": 4},
        ],
        remappings=[odometry, ("pointcloud", LaunchConfiguration("lidar_topic")),
                    ("local_navigation_goal", "/move_base_simple/goal")],
        on_exit=Shutdown(reason="Planner exited"),
    )
    control = Node(
        package="pci_general", executable="pci_general_ros_node", name="pci_general",
        output="screen",
        parameters=[{"use_sim_time": True, "init_motion": pci["init_motion"],
                     "integrated_cloud_frame": "rmf_owl/laser_link/laser",
                     "integrated_cloud_timeout": 1.5,
                     "goal_tolerance": settings["goal_tolerance"],
                     "goal_yaw_tolerance": settings["goal_yaw_tolerance"],
                     "odometry_timeout": settings["odometry_timeout"]}],
        remappings=[odometry, ("planner_server", LaunchConfiguration("planner_service")),
                    ("planner_homing_server", "/gbplanner_ros_homing"),
                    ("gbplanner_path", settings["path_topic"]),
                    ("controller/ready", LaunchConfiguration("readiness_topic")),
                    ("planner_control_interface/stop_request", settings["stop_topic"])],
        on_exit=Shutdown(reason="PCI exited"),
    )
    return LaunchDescription([
        DeclareLaunchArgument("planner_service", default_value="/gbplanner_ros"),
        DeclareLaunchArgument("odometry_topic", default_value="/rmf_owl/odometry"),
        DeclareLaunchArgument("lidar_topic", default_value="/rmf_owl/lidar/points"),
        DeclareLaunchArgument("readiness_topic", default_value="/rmf_owl/controller/ready"),
        DeclareLaunchArgument("start_sim", default_value="true"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        sim, planner, control,
    ])
