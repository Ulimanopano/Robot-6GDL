"""Demo completa: ros2_control (mock hardware) + robot_state_publisher + move_group + RViz2 (MotionPlanning).

  ros2 launch proyecto6gdl demo.launch.py
  ros2 launch proyecto6gdl demo.launch.py use_rviz:=false
  ros2 launch proyecto6gdl demo.launch.py rviz_config:=/ruta/otra.rviz
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('proyecto6gdl', package_name='proyecto6gdl')
        .robot_description(file_path='urdf/proyecto6gdl_moveit.urdf.xacro')
        .robot_description_semantic(file_path='config/proyecto6gdl.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
    pkg = str(moveit_config.package_path)

    use_rviz = LaunchConfiguration('use_rviz')

    # 1) Estado del robot -> /tf
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[moveit_config.robot_description])

    # 2) ros2_control con mock hardware
    ros2_control = Node(
        package='controller_manager', executable='ros2_control_node', output='screen',
        parameters=[moveit_config.robot_description,
                    os.path.join(pkg, 'config', 'ros2_controllers.yaml')])

    spawners = [
        Node(package='controller_manager', executable='spawner', output='screen', arguments=[name])
        for name in ('joint_state_broadcaster', 'arm_controller')
    ]

    # 3) move_group
    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='screen',
        parameters=[moveit_config.to_dict(), {
            'publish_robot_description_semantic': True,
            'publish_planning_scene': True,
            'publish_geometry_updates': True,
            'publish_state_updates': True,
            'publish_transforms_updates': True,
            'monitor_dynamics': False,
        }])

    # 4) RViz2 con el plugin MotionPlanning.
    # OJO: con MoveIt 2.12.4 el plugin falla ('loadRobotModel ... {double} ... {string}') si RViz recibe
    # parametros de tipo double (joint_limits, kinematics_solver_timeout...). A RViz solo se le pasa el
    # nombre del solver (string) para los marcadores interactivos; move_group usa el kinematics.yaml completo.
    rviz_kinematics = {'robot_description_kinematics': {
        'arm': {'kinematics_solver': moveit_config.robot_description_kinematics[
            'robot_description_kinematics']['arm']['kinematics_solver']}}}
    rviz = Node(
        package='rviz2', executable='rviz2', output='log', condition=IfCondition(use_rviz),
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[moveit_config.planning_pipelines, rviz_kinematics])

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(pkg, 'config', 'moveit.rviz'),
                              description='archivo .rviz'),
        rsp, ros2_control, *spawners, move_group, rviz,
    ])
