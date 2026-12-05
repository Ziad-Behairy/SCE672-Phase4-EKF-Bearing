"""Tag detector + bearing-EKF drive node. Start the robomaster driver first, in its own terminal:

    ros2 launch robomaster_ros ep.launch conn_type:=sta video_resolution:=720 chassis_timeout:=0.6 tof_0:=true

Then, one trial:
    ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:=3
    ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:=3 save_frames:=true    # filmed trial (video frames)
Calibration drive (no tag needed, logs to data/calibration/drive_NN; scripts/calib_odom.py runs this for you):
    ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:=1 calib:=true

The whole launch ends when the drive node finishes (DONE), so nothing keeps running afterwards.
All numbers come from config/params.yaml of the repo (found through the --symlink-install link, $PHASE4_ROOT,
or repo_root:=...).
"""
import os
import time
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def repo_root(hint):
    cands = [Path(os.path.expanduser(hint))] if hint else []
    if os.environ.get('PHASE4_ROOT'):
        cands.append(Path(os.path.expanduser(os.environ['PHASE4_ROOT'])))
    cands += list(Path(os.path.realpath(__file__)).parents)     # symlink-install: back into the repo
    cands += [Path.cwd(), *Path.cwd().parents]
    for c in cands:
        if (c / 'config' / 'params.yaml').is_file() and (c / 'ekf_bearing').is_dir():
            return c.resolve()
    raise RuntimeError('Phase 4 repo not found: pass repo_root:=/path/to/repo or export PHASE4_ROOT=/path/to/repo')


def truthy(text):
    return text.strip().lower() in ('1', 'true', 'yes', 'on')


def setup(context):
    trial = int(LaunchConfiguration('trial').perform(context))
    calib = truthy(LaunchConfiguration('calib').perform(context))
    root = repo_root(LaunchConfiguration('repo_root').perform(context))
    frames = ''
    if truthy(LaunchConfiguration('save_frames').perform(context)) and not calib:
        frames = str(root / 'data' / 'frames' / f'trial_{trial:02d}' / time.strftime('%Y%m%d_%H%M%S'))
    detector = Node(package='rm_bearing_ekf', executable='tag_detector', name='tag_detector', output='screen',
                    parameters=[{'repo_root': str(root), 'save_frames_dir': frames}])
    drive = Node(package='rm_bearing_ekf', executable='drive_node', name='bearing_drive', output='screen',
                 emulate_tty=True, parameters=[{'trial': trial, 'calib': calib, 'repo_root': str(root)}])
    stop_all = RegisterEventHandler(OnProcessExit(target_action=drive, on_exit=[EmitEvent(event=Shutdown(
        reason='drive node finished'))]))
    return [detector, drive, stop_all]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('trial', description='trial number 1..10 (or calibration drive number with calib:=true)'),
        DeclareLaunchArgument('calib', default_value='false', description='odometry calibration drive (no tag needed)'),
        DeclareLaunchArgument('save_frames', default_value='false',
                              description='save annotated camera frames to data/frames/trial_NN/ for the video'),
        DeclareLaunchArgument('repo_root', default_value='', description='Phase 4 repo (auto-detected if empty)'),
        OpaqueFunction(function=setup),
    ])
