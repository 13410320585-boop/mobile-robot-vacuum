import os
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # ====================== 路径配置（Jazzy 标准写法） ======================
    tbot_nav2 = get_package_share_directory('tbot_nav2')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    tbot_description = get_package_share_directory('tbot_description')

    # 真实机器人必须关闭仿真时间
    use_sim_time = launch.substitutions.LaunchConfiguration('use_sim_time', default='false')

    # ====================== 🗺️ 只改这里：你的地图文件名 ======================
    map_yaml = launch.substitutions.LaunchConfiguration(
        'map', default=os.path.join(tbot_nav2, 'maps', 'map_saodi.yaml')
    )

    # ====================== Nav2 参数（你从 Jazzy 拷贝过来的） ======================
    nav2_param_file = launch.substitutions.LaunchConfiguration(
        'params_file', default=os.path.join(tbot_nav2, 'config', 'nav2_params.yaml')
    )

    # URDF 模型（必须加载）
    urdf_model = os.path.join(tbot_description, 'urdf', 'tbot.urdf')

    # RViz 自动导航配置（Jazzy 官方自带，启动就有模型+地图+路径+代价图）
    rviz_config = os.path.join(nav2_bringup, 'rviz', 'nav2_default_view.rviz')

    # ====================== 启动列表 ======================
    return launch.LaunchDescription([
        # 声明参数
        launch.actions.DeclareLaunchArgument('use_sim_time', default_value=use_sim_time),
        launch.actions.DeclareLaunchArgument('map', default_value=map_yaml),
        launch.actions.DeclareLaunchArgument('params_file', default_value=nav2_param_file),

        # 1. 加载机器人 URDF（TF 坐标）
        launch_ros.actions.Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            arguments=[urdf_model],
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # 2. 启动底盘驱动
        launch_ros.actions.Node(
            package='my_base',
            executable='my_base',
            name='my_base_node',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),

        # 3. 启动镭神激光雷达 lsn10p
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('lslidar_driver'), 'launch', 'lsn10p_launch.py')
            ),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),

        # 4. 启动 Nav2 导航（Jazzy 官方）
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': map_yaml,
                'use_sim_time': use_sim_time,
                'params_file': nav2_param_file,
            }.items(),
        ),

        # 5. 启动 RViz（自动加载模型、地图、代价地图、路径）
        launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ])
