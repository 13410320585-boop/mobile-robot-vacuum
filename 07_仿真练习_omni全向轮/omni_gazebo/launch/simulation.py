import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_omni_gazebo = get_package_share_directory('omni_gazebo')
    
    # 关键路径配置
    world_file = os.path.join(pkg_omni_gazebo, 'worlds', 'room.world')
    robot_xacro_file = os.path.join(pkg_omni_gazebo, 'urdf', 'omni_robot.xacro')
    rviz_config = os.path.join(pkg_omni_gazebo, 'launch', 'path_rviz.rviz')

    # 机器人描述生成
    robot_description = ParameterValue(
        Command([
            'xacro ',
            PathJoinSubstitution([
                pkg_omni_gazebo,
                'urdf/omni_robot.xacro'
            ])
        ]),
        value_type=str
    )

    # 声明启动参数
    declare_world_cmd = DeclareLaunchArgument(
        'world', default_value=world_file,
        description='Path to the world file'
    )

    # Gazebo启动
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': LaunchConfiguration('world')}.items()
    )

    # 机器人状态发布器
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description
        }]
    )

    # 生成机器人模型
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'omni_robot', '-topic', '/robot_description'],
        output='screen'
    )

    # RViz2节点
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # 新增：轨迹记录节点
    trajectory_recorder = Node(
        package='omni_gazebo',
        executable='tf_trajectory_recorder',
        name='tf_trajectory_recorder',
        parameters=[{
            'target_frame': 'odom',          # 目标坐标系
            'source_frame': 'base_footprint',# 源坐标系
            'publish_rate': 20.0             # 发布频率(Hz)
        }],
        output='screen'
    )

    return LaunchDescription([
        declare_world_cmd,
        gazebo_launch,
        robot_state_publisher,
        spawn_robot,
        rviz_node,
        trajectory_recorder  # 新增的轨迹记录节点
    ])
