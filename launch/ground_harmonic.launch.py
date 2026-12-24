"""GBPlanner, CPU elevation mapping and the stock docker/main UGV simulation."""
import yaml
from ament_index_python.packages import get_package_share_path as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import FrontendLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    robot = get("platform")
    bringup = share("robot_sim_bringup")
    config = bringup / "config/gbplanner/ugv" / robot
    pci = yaml.safe_load((config / "planner_control_interface_config.yaml").read_text())
    if pci["robot_type"] != "kGround" or pci["world_frame_id"] != ("odom" if robot == "b2" else f"{robot}/odom"):
        raise ValueError("Inconsistent ground profile")
    sensor = {"smb": "smb/base_link/velodyne", "scout_mini": "scout_mini/lidar_link/laser",
              "b2": "vlp16"}[robot]
    return [
        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(str(bringup / "launch/sim/ugv/ugv_sim.launch.xml")),
            launch_arguments={"ugv_name": robot, "start_rviz": get("rviz"),
                              "start_gz_gui": get("gui"), "use_planner_config": "true"}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share("gbplanner") / "launch/ground.launch.py")),
            launch_arguments={"platform": robot, "use_sim_time": "true"}.items()),
        Node(package="pci_general", executable="pci_general_ros_node", name="pci_general", output="screen",
             parameters=[{"use_sim_time": True, "ground_robot": robot, "world_frame": pci["world_frame_id"],
                          "init_motion": pci["init_motion"], "robot_type": pci["robot_type"],
                          "goal_tolerance": pci["path_end_dist_thr"],
                          "goal_yaw_tolerance": pci["path_progression_yaw_thr"],
                          # A moving UGV can progress while the planner computes its next route.
                          "start_tolerance": pci["path_progression_dist_thr_min"],
                          "integrated_cloud_frame": sensor}],
             remappings=[("odometry", f"/{robot}/ground_truth/state"), ("gbplanner_path", f"/{robot}/path"),
                         ("planner_control_interface/stop_request", f"/{robot}/stop_path"),
                         ("planner_server", "/gbplanner_ros"), ("planner_homing_server", "/gbplanner_ros_homing")],
             on_exit=Shutdown(reason="Ground PCI exited")),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("platform", choices=["smb", "scout_mini", "b2"], default_value="smb"),
        DeclareLaunchArgument("gui", choices=["true", "false"], default_value="false"),
        DeclareLaunchArgument("rviz", choices=["true", "false"], default_value="false"),
        OpaqueFunction(function=setup),
    ])
