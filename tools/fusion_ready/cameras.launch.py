"""Live dual Kinect launch with explicit Python, model and serial arguments."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ws = Path(__file__).resolve().parents[2]
    defaults = {
        'pose_python': str(ws / '.venv-mediapipe/bin/python'),
        'model': str(ws / 'models/pose_landmarker_lite.task'),
        'front_serial': '501294742442',
        'back_serial': '000441552747',
        'input_mirrored': 'true',
    }
    actions = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    for cam in ('front', 'back'):
        prefix = '/kinect_' + cam
        actions.append(Node(
            package='kinect_v2_ros2_driver', executable='kinect_publisher',
            namespace=prefix, name='driver', output='screen', parameters=[{
                'serial': ParameterValue(LaunchConfiguration(cam + '_serial'), value_type=str),
                'frame_prefix': 'kinect_' + cam,
                'packet_pipeline': 'opengl', 'enable_registration': True,
            }]))
        actions.append(ExecuteProcess(cmd=[
            LaunchConfiguration('pose_python'), '-m', 'ur3_pose_tracking_2d.pose_node',
            '--ros-args', '-r', '__node:=pose2d_' + cam,
            '-p', 'image_topic:=' + prefix + '/color_registered/image_raw',
            '-p', 'output_prefix:=' + prefix + '/pose2d',
            '-p', ['model_path:=', LaunchConfiguration('model')],
            '-p', 'max_width:=384', '-p', 'max_fps:=8.0',
            '-p', ['input_mirrored:=', LaunchConfiguration('input_mirrored')],
            '-p', 'publish_overlay:=true'], output='screen'))
        actions.append(ExecuteProcess(cmd=[
            LaunchConfiguration('pose_python'), '-m', 'ur3_pose_tracking_3d.node',
            '--ros-args', '-r', '__node:=pose3d_' + cam,
            '-p', 'prefix:=' + prefix], output='screen'))
    return LaunchDescription(actions)
