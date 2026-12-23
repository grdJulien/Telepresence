# 3dMovie.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    hd_pair = Node(
        package='video_streaming',
        executable='stereo_anaglyph_node',
        name='hd_anaglyph',                      # unique node name per pair
        output='screen',
        parameters=[{
            'stereo_params_file': './data/stereo_params.xml',
            'cam_left_index': 2,
            'cam_right_index': 4,
            'anaglyph_topic': 'hd/anaglyph',
            'left_topic': 'hd/left/image_rect',
            'right_topic': 'hd/right/image_rect',
            'publish_rectified': False,
        }],
    )

    wide_pair = Node(
        package='video_streaming',
        executable='stereo_anaglyph_node',
        name='wide_anaglyph',
        output='screen',
        parameters=[{
            'stereo_params_file': './data/stereo_wide_angle_params.xml',
            'cam_left_index': 6,                 # confirm with v4l2-ctl
            'cam_right_index': 8,                # confirm with v4l2-ctl
            'anaglyph_topic': 'wide/anaglyph',
            'left_topic': 'wide/left/image_rect',
            'right_topic': 'wide/right/image_rect',
            'publish_rectified': False,
        }],
    )

    return LaunchDescription([hd_pair, wide_pair])