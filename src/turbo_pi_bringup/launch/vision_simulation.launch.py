#!/usr/bin/env python3
"""
Complete simulation setup for testing OpenCV vision module
Includes Gazebo world, robot model, and test scenarios
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Node
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for vision simulation."""
    
    # Declare launch arguments
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='empty.world',
        description='World file to load in Gazebo'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    # Get package directories
    turbo_pi_bringup = FindPackageShare('turbo_pi_bringup')
    
    # Launch Gazebo with empty world
    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('gazebo_ros'),
            'launch',
            'gazebo.launch.py'
        ]),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }.items()
    )
    
    # Launch robot state publisher and spawn robot
    robot_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            turbo_pi_bringup,
            'launch',
            'robot.launch.py'
        ]),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }.items()
    )
    
    return LaunchDescription([
        world_arg,
        use_sim_time_arg,
        gazebo,
        robot_launch,
    ])