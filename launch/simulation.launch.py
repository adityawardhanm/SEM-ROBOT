#!/usr/bin/env python3
# simulation.launch.py
# Single ROS 2 launch file for the complete SEM_ROBOT demo.
#
# Start order (timed to avoid race conditions):
#   t=0   Gazebo  — TurtleBot3 house world + robot model
#   t=0   Nav2    — AMCL localisation + costmaps + DWB controller
#   t=0   RViz2   — map / laser / path / robot-model visualisation
#   t=5   PlanSys2 — PDDL domain loaded, planner + problem expert up
#   t=5   occupancy_simulator — /occupancy/<wp> + /energy_cost topics
#   t=15  energy_manager — reads plan, drives BT, prints dashboard
#
# Run via:   ros2 launch SEM_ROBOT simulation.launch.py
# Or use:    bash run.sh        (handles sourcing + colcon build first)
#
# github : adityawardhanm

import os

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



def generate_launch_description():
    pkg_share  = get_package_share_directory('SEM_ROBOT')
    pddl_domain = os.path.join(pkg_share, 'pddl', 'domain.pddl')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    map_yaml    = os.path.join(pkg_share, 'Maps', 'house_explored.yaml')
    rviz_cfg    = os.path.join(pkg_share, 'config', 'sem_robot.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # ---------------------------------------------------------------- args
    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use Gazebo simulation clock')

    # ---------------------------------------------------------------- Gazebo
    tb3_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('turtlebot3_gazebo'),
            'launch', 'turtlebot3_house.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'x_pose': '-2.587',
            'y_pose':  '3.259',
        }.items(),
    )

    # ---------------------------------------------------------------- Nav2
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'),
            'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map':          map_yaml,
            'params_file':  nav2_params,
        }.items(),
    )

    # ---------------------------------------------------------------- RViz2
    # Falls back gracefully if the .rviz config is missing (uses Nav2 default).
    rviz_config = rviz_cfg if os.path.exists(rviz_cfg) else os.path.join(
        get_package_share_directory('nav2_bringup'),
        'rviz', 'nav2_default_view.rviz')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='log',   # suppress RViz spam from main terminal
    )

    # ---------------------------------------------------------------- PlanSys2
    plansys2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_bringup'),
            'launch', 'plansys2_bringup_launch_monolithic.py')),
        launch_arguments={'model_file': pddl_domain}.items(),
    )

    # ---------------------------------------------------------------- Our nodes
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
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        declare_sim_time,

        # t = 0 s
        LogInfo(msg='[SEM_ROBOT] Starting Gazebo + Nav2 + RViz2 ...'),
        tb3_gazebo,
        nav2_bringup,
        rviz,

        # t = 5 s  — Gazebo/Nav2 topics are up, safe to start PlanSys2 + sim
        TimerAction(period=5.0, actions=[
            LogInfo(msg='[SEM_ROBOT] Starting PlanSys2 + occupancy simulator ...'),
            plansys2,
            occupancy_simulator,
        ]),

        # t = 15 s — PlanSys2 services confirmed up, energy_manager can plan
        TimerAction(period=15.0, actions=[
            LogInfo(msg='[SEM_ROBOT] Starting energy_manager ...'),
            energy_manager,
        ]),
    ])
