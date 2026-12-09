#!/usr/bin/env python3
import os
import random
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_WAYPOINTS = {
    'top_left_room':       (5.396,  1.829),
    'top_right_room':      (5.896, -2.571),
    'center_room':         (-2.904,  3.029),
    'center_storage_room': (1.596,   2.929),
    'bottom_left_room':    (-6.904,  3.929),
    'bottom_right_room':   (-5.804, -1.271),
}


def generate_launch_description():
    pkg_share  = get_package_share_directory('SEM_ROBOT')
    pddl_domain = os.path.join(pkg_share, 'pddl', 'domain.pddl')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    map_yaml    = os.path.join(pkg_share, 'Maps', 'house_explored.yaml')
    rviz_cfg    = os.path.join(pkg_share, 'config', 'sem_robot.rviz')

    start_name = random.choice(list(_WAYPOINTS.keys()))
    start_x, start_y = _WAYPOINTS[start_name]
    print(f'[SEM_ROBOT] Random start waypoint: {start_name}  ({start_x}, {start_y})')

    with open(nav2_params, 'r') as f:
        params_data = yaml.safe_load(f)
    params_data['amcl']['ros__parameters']['initial_pose.x'] = float(start_x)
    params_data['amcl']['ros__parameters']['initial_pose.y'] = float(start_y)
    _tmp = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
    yaml.dump(params_data, _tmp)
    _tmp.flush()
    nav2_params_runtime = _tmp.name

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use Gazebo simulation clock')

    tb3_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('turtlebot3_gazebo'),
            'launch', 'turtlebot3_house.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'x_pose': str(start_x),
            'y_pose': str(start_y),
        }.items(),
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'),
            'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map':          map_yaml,
            'params_file':  nav2_params_runtime,
        }.items(),
    )

    rviz_config = rviz_cfg if os.path.exists(rviz_cfg) else os.path.join(
        get_package_share_directory('nav2_bringup'),
        'rviz', 'nav2_default_view.rviz')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='log',
    )

    plansys2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_bringup'),
            'launch', 'plansys2_bringup_launch_monolithic.py')),
        launch_arguments={'model_file': pddl_domain}.items(),
    )

    occupancy_simulator = Node(
        package='SEM_ROBOT',
        executable='occupancy_simulator.py',
        name='occupancy_simulator',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    energy_manager = Node(
        package='SEM_ROBOT',
        executable='energy_manager.py',
        name='energy_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'start_waypoint': start_name,
        }],
    )

    return LaunchDescription([
        declare_sim_time,
        LogInfo(msg='[SEM_ROBOT] Starting Gazebo + Nav2 + RViz2 ...'),
        tb3_gazebo,
        nav2_bringup,
        rviz,
        TimerAction(period=5.0, actions=[
            LogInfo(msg='[SEM_ROBOT] Starting PlanSys2 + occupancy simulator ...'),
            plansys2,
            occupancy_simulator,
        ]),
        TimerAction(period=15.0, actions=[
            LogInfo(msg='[SEM_ROBOT] Starting energy_manager ...'),
            energy_manager,
        ]),
    ])
