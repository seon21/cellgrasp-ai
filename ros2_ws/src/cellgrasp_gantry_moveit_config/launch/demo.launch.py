"""Humble simulation-only launch template; Ubuntu runtime validation pending."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    desc = Path(get_package_share_directory("cellgrasp_gantry_description"))
    config = Path(get_package_share_directory("cellgrasp_gantry_moveit_config"))
    moveit = (MoveItConfigsBuilder("cellgrasp_gantry", package_name="cellgrasp_gantry_moveit_config")
              .robot_description(file_path=str(desc / "urdf/cellgrasp_gantry.urdf.xacro"),
                                 mappings={"planning_safe": "true", "mock_control": "true"})
              .robot_description_semantic(file_path="config/cellgrasp_gantry.srdf")
              .robot_description_kinematics(file_path="config/kinematics.yaml")
              .joint_limits(file_path="config/joint_limits.yaml")
              .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
              .trajectory_execution(file_path="config/moveit_controllers.yaml")
              .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
              .to_moveit_configs())
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[moveit.robot_description]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[moveit.robot_description, str(config / "config/ros2_controllers.yaml")], output="screen"),
        Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager", "--controller-manager-timeout", "60"]),
        Node(package="controller_manager", executable="spawner", arguments=["gantry_controller", "--controller-manager", "/controller_manager", "--controller-manager-timeout", "60"]),
        Node(package="moveit_ros_move_group", executable="move_group", parameters=[moveit.to_dict()], output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(config / "config/moveit.rviz")], parameters=[moveit.to_dict()], output="screen"),
    ])
