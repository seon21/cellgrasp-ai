from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    model = PathJoinSubstitution([FindPackageShare("cellgrasp_gantry_description"), "urdf", "cellgrasp_gantry.urdf.xacro"])
    desc = {"robot_description": ParameterValue(Command([FindExecutable(name="xacro"), " ", model, " planning_safe:=true mock_control:=false"]), value_type=str)}
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[desc]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", parameters=[desc]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", PathJoinSubstitution([FindPackageShare("cellgrasp_gantry_description"),"launch","display.rviz"])]),
    ])
