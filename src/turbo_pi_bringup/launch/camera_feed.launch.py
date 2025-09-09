#!/usr/bin/env python3
"""
Launch file to start camera feed from laptop webcam
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for camera feed."""
    
    # Declare launch arguments
    device_arg = DeclareLaunchArgument(
        'device',
        default_value='/dev/video0',
        description='Video device path'
    )
    
    width_arg = DeclareLaunchArgument(
        'width',
        default_value='640',
        description='Image width'
    )
    
    height_arg = DeclareLaunchArgument(
        'height',
        default_value='480',
        description='Image height'
    )
    
    # Camera publisher node using image_tools
    cam2image_node = Node(
        package='image_tools',
        executable='cam2image',
        name='camera_publisher',
        parameters=[{
            'device_id': 0,  # Usually 0 for first camera
            'width': LaunchConfiguration('width'),
            'height': LaunchConfiguration('height'),
            'frequency': 30.0
        }],
        remappings=[
            ('image', '/camera/image_raw')
        ]
    )
    
    # Image viewer node
    showimage_node = Node(
        package='image_tools',
        executable='showimage',
        name='image_viewer',
        remappings=[
            ('image', '/camera/image_raw')
        ]
    )
    
    return LaunchDescription([
        device_arg,
        width_arg, 
        height_arg,
        cam2image_node,
        showimage_node,
    ])