"""Launch the docker/main Owl simulation with native Jazzy planning and PCI."""
from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _forest_rviz(bringup):
    # Keep the installed panel and displays, but center the view on the trail.
    config = yaml.safe_load((bringup / "config/rviz/ui.rviz").read_text())
    view = config["Visualization Manager"]["Views"]["Current"]
    view.update({"Focal Point": {"X": 0.0, "Y": 0.0, "Z": 0.0},
                 "Distance": 98.0, "Pitch": 1.48, "Yaw": 0.0})
    with NamedTemporaryFile(mode="w", suffix=".rviz", delete=False) as tmp:
        yaml.safe_dump(config, tmp, sort_keys=False)
    path = Path(tmp.name)

    def cleanup(context):
        path.unlink(missing_ok=True)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(package="rviz2", executable="rviz2", namespace="rmf_owl", name="rviz2_ui",
             arguments=["-d", str(path)], parameters=[{"use_sim_time": True}], output="screen"),
    ]


def _launch_owl(context):
    share = lambda package: Path(get_package_share_directory(package))
    bringup = share("robot_sim_bringup")
    owl = bringup / "config/gbplanner/uav/rmf_owl"
    pci = yaml.safe_load((owl / "planner_control_interface_config.yaml").read_text())
    controller = yaml.safe_load((bringup / "config/sim/uav/uav_controller.yaml").read_text())
    settings = controller["uav_controller"]["ros__parameters"]
    scene = {}
    planner_overrides = {}
    displays = []
    if LaunchConfiguration("scene").perform(context) == "forest_trail":
        scene = {
            "world": str(share("gz_sim_worlds") / "worlds/forest_trail.sdf"),
            "sim_name": "forest_trail", "x": "2.0", "y": "26.0", "z": "1.5", "yaw": "0.0",
        }
        # The surrounding hills return lidar hits but have no physical floor.
        # Leave 3 m inside the 64 x 72 m terrain. Preserve the Owl altitude band.
        planner_overrides = {
            "BoundedSpaceParams.Global.min_val": [-29.0, -33.0, -0.5],
            "BoundedSpaceParams.Global.max_val": [29.0, 33.0, 2.0],
            # Planning and TSDF updates share an executor. After planning,
            # integrate the newest pending scan instead of draining old DDS data.
            "pointcloud_queue_size": 1,
        }
        if (IfCondition(LaunchConfiguration("start_sim")).evaluate(context) and
                IfCondition(LaunchConfiguration("rviz")).evaluate(context)):
            displays = _forest_rviz(bringup)
    if IfCondition(LaunchConfiguration("start_sim")).evaluate(context):
        # spawn_uav.launch.xml inherits this model from the enclosing launch.
        # Other vehicles and standalone teleoperation use their original SDF.
        model = share("uav_simulator") / "models/rmf_owl/guarded.sdf"
        if not model.is_file():
            raise RuntimeError(f"Missing {model}. Rebuild the ros2/main UAV simulator overlay.")
        scene["model"] = str(model)
    sim = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(str(bringup / "launch/sim/uav/uav_sim.launch.xml")),
        launch_arguments={
            "uav_name": "rmf_owl",
            "start_gz_gui": LaunchConfiguration("gui"),
            "start_rviz": "false" if displays else LaunchConfiguration("rviz"),
            "control_source": "autonomous",
            **scene,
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
             "PlanningParams.freespace_cloud_enable": True, "integrator_threads": 4,
             **planner_overrides},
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
                     "goal_speed_tolerance": 0.10,
                     "tilt_limit_rad": 0.5235987755982988,  # 30 degrees from upright
                     "odometry_timeout": settings["odometry_timeout"]}],
        remappings=[odometry, ("planner_server", LaunchConfiguration("planner_service")),
                    ("planner_homing_server", "/gbplanner_ros_homing"),
                    ("gbplanner_path", settings["path_topic"]),
                    ("controller/ready", LaunchConfiguration("readiness_topic")),
                    ("planner_control_interface/stop_request", settings["stop_topic"])],
        on_exit=Shutdown(reason="PCI exited"),
    )
    return [sim, planner, control, *displays]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value="default", choices=["default", "forest_trail"],
                              description="Use the simulator defaults or the bounded Forest Trail preset"),
        DeclareLaunchArgument("planner_service", default_value="/gbplanner_ros"),
        DeclareLaunchArgument("odometry_topic", default_value="/rmf_owl/odometry"),
        DeclareLaunchArgument("lidar_topic", default_value="/rmf_owl/lidar/points"),
        DeclareLaunchArgument("readiness_topic", default_value="/rmf_owl/controller/ready"),
        DeclareLaunchArgument("start_sim", default_value="true"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=_launch_owl),
    ])
