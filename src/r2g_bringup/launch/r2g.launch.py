"""Sistemi baslatir.

    ros2 launch r2g_bringup r2g.launch.py                       # dagitik, RViz acik
    ros2 launch r2g_bringup r2g.launch.py mode:=central executor:=multi
    ros2 launch r2g_bringup r2g.launch.py mode:=split_cloud link_delay_ms:=150 rviz:=false
    ros2 launch r2g_bringup r2g.launch.py guard:=false          # korumasiz (ablasyon)

Her dugum ``respawn=True`` ile baslar: cokmesi halinde launch 2 s sonra yeniden baslatir.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from r2g_bringup.deploy import DEPLOY, EXECUTABLES


def _setup(context, *args, **kwargs):
    cfg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    mode = cfg('mode')
    dep = DEPLOY[mode]
    share = get_package_share_directory('r2g_bringup')
    params_file = os.path.join(share, 'config', 'params.yaml')
    world = cfg('world') or os.path.join(get_package_share_directory('r2g_sim'), 'worlds', 'factory.yaml')
    state_dir = tempfile.mkdtemp(prefix='r2g_state_')       # her calistirmada temiz checkpoint dizini
    log_dir = cfg('log_dir')
    respawn = cfg('respawn').lower() == 'true'
    delay = float(cfg('link_delay_ms'))

    actions = [SetEnvironmentVariable('R2G_WORLD', world), SetEnvironmentVariable('R2G_STATE_DIR', state_dir)]
    if log_dir:
        os.makedirs(log_dir, exist_ok=True)
        actions.append(SetEnvironmentVariable('R2G_RUN_DIR', log_dir))

    overrides = {
        'sim': {'publish_viz': True},
        'localization': {'publish_tf': True},
        'guard': {'enabled': cfg('guard').lower() == 'true'},
        'monitor': {'print_table': cfg('monitor_table').lower() == 'true'},
        'link': {'relays': dep['relays'] or [''], 'up.delay_ms': delay, 'down.delay_ms': delay,
                 'up.loss': float(cfg('link_loss')), 'down.loss': float(cfg('link_loss'))},
    }
    for n, p in dep['params'].items():
        overrides.setdefault(n, {}).update(p)

    # dugum adina gore anahtarlanmis ikinci parametre dosyasi (tek surecli kipte de dogru dugume gider)
    over_file = os.path.join(state_dir, 'overrides.yaml')
    with open(over_file, 'w', encoding='utf-8') as f:
        yaml.safe_dump({n: {'ros__parameters': p} for n, p in overrides.items()}, f)

    if mode == 'central':
        pkg, exe, _ = EXECUTABLES['central']
        actions.append(Node(package=pkg, executable=exe, output='screen', respawn=respawn, respawn_delay=2.0,
                            arguments=['--executor', cfg('executor')],
                            parameters=[params_file, over_file]))
    else:
        for name in dep['nodes']:
            pkg, exe, _ = EXECUTABLES[name]
            remaps = [tuple(r.split(':=')) for r in dep['remaps'].get(name, [])]
            actions.append(Node(package=pkg, executable=exe, name=name, output='screen', respawn=respawn,
                                respawn_delay=2.0, remappings=remaps,
                                parameters=[params_file, over_file]))
    if cfg('rviz').lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log',
                            arguments=['-d', os.path.join(share, 'rviz', 'r2g.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='distributed',
                              choices=['central', 'distributed', 'split_edge', 'split_cloud']),
        DeclareLaunchArgument('executor', default_value='single', choices=['single', 'multi']),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('guard', default_value='true', description='false: korumasiz calistir (ablasyon)'),
        DeclareLaunchArgument('respawn', default_value='true'),
        DeclareLaunchArgument('monitor_table', default_value='false'),
        DeclareLaunchArgument('link_delay_ms', default_value='20.0'),
        DeclareLaunchArgument('link_loss', default_value='0.0'),
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument('log_dir', default_value='', description='olcum CSV dizini (bos: kayit yok)'),
        OpaqueFunction(function=_setup),
    ])
