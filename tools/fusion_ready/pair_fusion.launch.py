"""Run measured camera-pair transform + existing fusion + visualizer in front frame."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    folder = Path(__file__).resolve().parent
    frame = 'kinect_front_depth_optical_frame'
    return LaunchDescription([
        DeclareLaunchArgument('calibration', description='Absolute path to measured kinect_pair_v1 JSON'),
        ExecuteProcess(cmd=['/usr/bin/python3', str(folder / 'to_front_frame.py'),
                            LaunchConfiguration('calibration')], output='screen'),
        Node(package='ur3_human_fusion', executable='fusion_node', name='pair_fusion',
             output='screen', parameters=[{
                 'front_topic': '/fusion_demo/front', 'back_topic': '/fusion_demo/back',
                 'output_topic': '/fusion_demo/fused', 'status_topic': '/fusion_demo/status',
                 'target_frame': frame,
             }]),
        ExecuteProcess(cmd=['/usr/bin/python3', str(folder / 'frame_markers.py')], output='screen'),
    ])
