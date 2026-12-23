# cameras.launch.py
import glob
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SYSFS = '/sys/class/video4linux'
WIDTH, HEIGHT, FRAMERATE = 640, 480, 30.0


def read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ''


def find_cameras():
    """Return [(video_number, name)] for every real capture node."""
    cameras = []
    paths = glob.glob(f'{SYSFS}/video*')
    for path in sorted(paths, key=lambda p: int(os.path.basename(p)[5:])):
        # each camera exposes several nodes; index 0 is the capture one,
        # the others are metadata nodes
        if read(f'{path}/index') != '0':
            continue
        cameras.append((int(os.path.basename(path)[5:]), read(f'{path}/name')))
    return cameras


def launch_setup(context):
    exclude = {
        int(x) for x in LaunchConfiguration('exclude').perform(context).split(',')
        if x.strip()
    }
    cameras = [(n, name) for n, name in find_cameras() if n not in exclude]

    if not cameras:
        return [LogInfo(msg='No cameras found.')]

    actions = []
    for n, name in cameras:
        actions.append(LogInfo(msg=f'Starting /dev/video{n} ({name}) -> /cam{n}/image_raw'))
        actions.append(Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='usb_cam',
            namespace=f'cam{n}',
            output='screen',
            parameters=[{
                'video_device': f'/dev/video{n}',
                'camera_name': f'cam{n}',
                'image_width': WIDTH,
                'image_height': HEIGHT,
                'framerate': FRAMERATE,
            }],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # comma-separated /dev/video numbers to skip, e.g. exclude:=0,6
        DeclareLaunchArgument('exclude', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])