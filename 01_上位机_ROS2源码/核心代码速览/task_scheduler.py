#!/usr/bin/env python3
import subprocess
import time
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(navigator, x, y, z, w):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()

    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = 0.0

    # 直接填写 RViz / amcl_pose 里面看到的 orientation.z 和 orientation.w
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = z
    pose.pose.orientation.w = w

    return pose


def navigate_to(navigator, target_pose, name):
    navigator.get_logger().info(f'开始导航到：{name}')
    navigator.goToPose(target_pose)

    while not navigator.isTaskComplete():
        time.sleep(0.2)

    result = navigator.getResult()

    if result == TaskResult.SUCCEEDED:
        navigator.get_logger().info(f'已到达：{name}')
        return True
    else:
        navigator.get_logger().error(f'导航失败：{name}')
        return False


def main():
    rclpy.init()

    navigator = BasicNavigator()

    # =========================
    # 1. 初始位置
    # 这里填你机器人每次启动时的固定初始位姿
    # x, y, z, w 都可以从 RViz 或 /amcl_pose 里看
    # =========================
    start_x = 0.18
    start_y = 0.201
    start_yaw = 0.045
    start_z = math.sin(start_yaw / 2.0)
    start_w = math.cos(start_yaw / 2.0)

    start_pose = make_pose(
        navigator,
        start_x,
        start_y,
        start_z,
        start_w
    )

    navigator.setInitialPose(start_pose)

    navigator.get_logger().info('等待 Nav2 启动完成...')
    navigator.waitUntilNav2Active(localizer='amcl')
    navigator.get_logger().info('初始定位已设置完成')

    # =========================
    # 2. 第二个房间门口坐标
    # 之后你只需要改这里
    # 建议用 RViz 导航到门口后，读取 /amcl_pose 的位姿
    # =========================
    room2_door_x = 2.00
    room2_door_y = 1.25
    room2_door_yaw = 0.055
    room2_door_z = math.sin(room2_door_yaw / 2.0)
    room2_door_w = math.cos(room2_door_yaw / 2.0)

    room2_door_pose = make_pose(
        navigator,
        room2_door_x,
        room2_door_y,
        room2_door_z,
        room2_door_w
    )

    # =========================
    # 3. 导航到第二个房间门口
    # =========================
    ok = navigate_to(navigator, room2_door_pose, '第二个房间门口')

    if not ok:
        navigator.get_logger().error('任务终止：没有成功到达清洁起点')
        rclpy.shutdown()
        return

    # =========================
    # 4. 启动清洁模式
    # =========================
    navigator.get_logger().info('开始清洁模式')

    clean_process = subprocess.Popen([
        'ros2',
        'run',
        'robot_control',
        'bow_controller'
    ])

    clean_process.wait()

    navigator.get_logger().info('清洁模式结束')

    # =========================
    # 5. 导航回起始点
    # =========================
    ok = navigate_to(navigator, start_pose, '起始点')

    if ok:
        navigator.get_logger().info('完整任务完成：已返回起点')
    else:
        navigator.get_logger().error('返回起点失败')

    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    