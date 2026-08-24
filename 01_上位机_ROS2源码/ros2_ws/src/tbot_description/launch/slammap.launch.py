import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_name = 'tbot_description'
    urdf_name = "tbot.urdf"

    ld = LaunchDescription()
    pkg_share = FindPackageShare(package=package_name).find(package_name)
    urdf_model_path = os.path.join(pkg_share, f'urdf/{urdf_name}')

    # 1. 机器人状态发布器
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        arguments=[urdf_model_path]
    )

    # 2. 关节状态GUI
    joint_state_publisher_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        arguments=[urdf_model_path]
    )

    # 3. RVIZ2 —— 修复版！不崩溃 + 自动显示所有
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-f', 'map'],
        parameters=[{
            'global_options.frame_rate': 10.0  # 和雷达10Hz匹配
        }]
    )

    # 4. 底盘驱动
    my_base_node = Node(
        package='my_base',
        executable='my_base',
        name='my_base',
        output='screen'
    )

    # 5. 雷达驱动
    lslidar_launch = IncludeLaunchDescription(
        FindPackageShare(package='lslidar_driver').find('lslidar_driver') + '/launch/lsn10p_launch.py'
    )

    # 6. SLAM 建图
    slam_toolbox_launch = IncludeLaunchDescription(
        FindPackageShare(package='slam_toolbox').find('slam_toolbox') + '/launch/online_async_launch.py'
    )

    ld.add_action(joint_state_publisher_node)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(rviz2_node)
    ld.add_action(my_base_node)
    ld.add_action(lslidar_launch)
    ld.add_action(slam_toolbox_launch)

    return ld
    