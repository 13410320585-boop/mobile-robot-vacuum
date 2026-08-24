import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue  # 新增关键导入

def generate_launch_description():
    pkg_omni_gazebo = get_package_share_directory('omni_gazebo')
    world_file = os.path.join(pkg_omni_gazebo, 'worlds', 'room.world')
    robot_xacro_file = os.path.join(pkg_omni_gazebo, 'urdf', 'omni_robot.xacro')

    # 修正robot_description生成方式
    robot_description = ParameterValue(
        Command([
            'xacro ',
            PathJoinSubstitution([
                get_package_share_directory('omni_gazebo'),
                'urdf/omni_robot.xacro'
            ])
        ]),
        value_type=str  # 明确声明为字符串类型
    )

    declare_world_cmd = DeclareLaunchArgument(
        'world', default_value=world_file,
        description='Path to the world file'
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': LaunchConfiguration('world')}.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description  # 使用修正后的参数
        }]
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'omni_robot', '-topic', '/robot_description'],
        output='screen'
    )

    return LaunchDescription([
        declare_world_cmd,
        gazebo_launch,
        robot_state_publisher,
        spawn_robot
    ])