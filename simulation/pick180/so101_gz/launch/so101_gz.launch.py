"""[so101_gz 用] Gazebo(Ignition Fortress)に SO-ARM101 を出して、ros2_control のコントローラーを起動する。
  使い方(コンテナの中): ros2 launch /workspace/pick180/so101_gz/launch/so101_gz.launch.py
"""
from launch import LaunchDescription
import os
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
HERE = '/workspace/pick180/so101_gz'   # 画面の始めのカメラは config/so101_gui.config(腕の正面から近く。2026-11-28)
def generate_launch_description():
    desc = open(f'{HERE}/so101_gz.urdf').read()
    sp = lambda name: Node(package='controller_manager', executable='spawner', arguments=[name, '-c', '/controller_manager'], output='screen')
    return LaunchDescription([
        ExecuteProcess(cmd=['ign', 'gazebo', '-r', '--gui-config', f'{HERE}/config/so101_gui.config', f'{HERE}/worlds/so101_world.sdf'], output='screen',
                       additional_env={'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': os.environ.get('LD_LIBRARY_PATH', '')}),   # ign_ros2_control のプラグインを見つけるため
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': desc, 'use_sim_time': True}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock']),
        TimerAction(period=5.0, actions=[Node(package='ros_gz_sim', executable='create', output='screen',
                                              arguments=['-name', 'so101', '-topic', 'robot_description', '-z', '0.0'])]),
        TimerAction(period=12.0, actions=[sp('joint_state_broadcaster'), sp('arm_controller'), sp('gripper_controller')]),
    ])
