import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_arena = get_package_share_directory('abu_arena_sim')
    pkg_robot = get_package_share_directory('abu_robot_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    models_path = os.path.join(pkg_arena, 'models')
    world_path = os.path.join(pkg_arena, 'worlds', 'robocon2027.world')
    br_sdf_path = os.path.join(pkg_robot, 'meshes', 'br', 'model.sdf')
    tr_sdf_path = os.path.join(pkg_robot, 'meshes', 'tr', 'model.sdf')

    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    new_model_path = f"{models_path}:{existing_model_path}" if existing_model_path else models_path

    spawn_br = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'br',
            '-file', br_sdf_path,
            '-x', '-4.22', '-y', '-5.15', '-z', '0.20',
            '-Y', '1.5708',
            
        ],
        output='screen',
    )

    spawn_tr = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'tr',
            '-file', tr_sdf_path,
            '-x', '-5.12', '-y', '-5.15', '-z', '0.20',
            '-Y', '1.5708',
        ],
        output='screen',
    )

    return LaunchDescription([
        SetEnvironmentVariable(name='GAZEBO_MODEL_PATH', value=new_model_path),
        SetEnvironmentVariable(name='GAZEBO_MODEL_DATABASE_URI', value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={'world': world_path}.items(),
        ),
        spawn_br,
        spawn_tr,
    ])
