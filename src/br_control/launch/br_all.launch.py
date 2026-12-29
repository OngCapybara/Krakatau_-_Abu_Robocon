from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='br_control',
            executable='compass_node',
            name='compass_node',
            output='screen'
        ),
        Node(
            package='br_control',
            executable='drive_node',
            name='drive_node',
            output='screen'
        ),
        Node(
            package='br_control',
            executable='gripper_node',
            name='gripper_node',
            output='screen'
        ),
        Node(
            package='br_control',
            executable='stairs_node',
            name='stairs_node',
            output='screen'
        ),
        # Dimatikan supaya urutan misi 100% dipegang oleh Web GCS (gcs_node.py)
        # Node(
        #     package='br_control',
        #     executable='mission_node',
        #     name='mission_node',
        #     output='screen',
        # ),
    ])