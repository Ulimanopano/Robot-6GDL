"""RViz2 + joint_state_publisher_gui para ver el robot 6 GDL V13.

  ros2 launch proyecto6gdl display.launch.py
  ros2 launch proyecto6gdl display.launch.py use_gui:=false
  ros2 launch proyecto6gdl display.launch.py use_gui:=false use_jsp:=false   # tu propio nodo publica /joint_states
  ros2 launch proyecto6gdl display.launch.py rviz_config:=/ruta/otra.rviz
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = 'proyecto6gdl'
    xacro_file = PathJoinSubstitution([FindPackageShare(pkg), 'urdf', 'proyecto6gdl.urdf.xacro'])
    rviz_cfg = LaunchConfiguration('rviz_config')
    default_rviz = os.path.join(get_package_share_directory(pkg), 'rviz', 'display.rviz')
    use_jsp = LaunchConfiguration('use_jsp')
    use_gui = LaunchConfiguration('use_gui')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true',
                              description='true: joint_state_publisher_gui; false: joint_state_publisher sin GUI'),
        DeclareLaunchArgument('use_jsp', default_value='true',
                              description='false: no lanza ningun joint_state_publisher (otro nodo publica /joint_states)'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz, description='archivo .rviz'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(PythonExpression(["'", use_gui, "' == 'true' and '", use_jsp, "' == 'true'"]))),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=IfCondition(PythonExpression(["'", use_gui, "' != 'true' and '", use_jsp, "' == 'true'"]))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg], output='screen'),
    ])
