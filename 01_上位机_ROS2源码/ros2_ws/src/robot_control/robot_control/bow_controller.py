#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
import sys
import signal


class BowTurnController(Node):
    def __init__(self):
        super().__init__('bow_turn_controller')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        self.timer = self.create_timer(0.02, self.control_loop)  # 提高控制频率到50Hz

        # =========================
        # 鼓风机服务
        # =========================
        self.blower_client = self.create_client(SetBool, '/set_blower')
        self.blower_available = False
        self.cleaned_up = False

        self.get_logger().info('Waiting for /set_blower service...')
        if not self.blower_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Service /set_blower not available! Blower will not work.')
        else:
            self.blower_available = True
            self.get_logger().info('Blower service connected')
            self.set_blower(True)

        signal.signal(signal.SIGINT, self.signal_handler)

        # =========================
        # 房间参数
        # =========================
        self.room_size = 1.60          # 房间长度从1.75调整为1.60米
        self.robot_size = 0.26

        self.forward_distance = self.room_size - self.robot_size
        self.row_spacing = 0.30       # 行间距从0.3调整为0.30米
        self.total_rows = 6           #实测走完直行6行能走完

        # =========================
        # 速度参数
        # =========================
        self.linear_speed = 0.15
        self.shift_speed = 0.12

        self.max_angular_speed = 0.8
        self.min_angular_speed = 0.12

        # =========================
        # yaw 转弯闭环参数 - 改进版
        # =========================
        # PID参数
        self.angular_kp = 0.9      # 比例系数，减小以减少过冲
        self.angular_ki = 0.05    # 积分系数，消除稳态误差
        self.angular_kd = 0.3     # 微分系数，抑制振荡
        
        # 积分项限制
        self.integral_max = 0.3   # 减小积分项上限，从0.5到0.3
        self.integral_min = -0.3  # 减小积分项下限，从-0.5到-0.3
        self.integral_sum = 0.0   # 积分累加
        self.last_error = 0.0     # 上一次误差
        
        # 容差设置（放宽容差避免死循环）
        self.yaw_tolerance_deg = 3.5  # 从1.5°放宽到3.5°，避免过度调整
        self.yaw_tolerance = math.radians(self.yaw_tolerance_deg)
        
        # 速度规划参数
        self.ramp_distance = math.radians(8.0)   # 恢复为8°
        self.min_ramp_speed = 0.05               # 恢复为0.05 rad/s
        
        # 简化：移除复杂的误差补偿机制
        # 对于弓字型路径，简单的PID控制通常足够
        # 如果仍有偏差问题，可以通过调整PID参数解决
        
        # =========================
        # 直行 / 横移 yaw 保持参数
        # =========================
        self.angular_kp_straight = 0.6           # 减小直行保持的KP
        self.max_straight_angular_speed = 0.12   # 降低最大直行角速度

        # =========================
        # 时间参数
        # =========================
        self.forward_time = self.forward_distance / self.linear_speed
        self.shift_time = self.row_spacing / self.shift_speed
        self.pause_time = 0.8

        # =========================
        # 状态变量
        # =========================
        self.state = 'WAIT_ODOM'
        self.row_count = 0
        self.turn_step = 0

        self.current_yaw = None
        self.target_yaw = None
        self.base_yaw = None
        self.straight_yaw = None

        self.action_start_time = self.get_clock().now()

        self.get_logger().info('弓字型固定方向 yaw 闭环控制节点启动（简化稳定版）')
        self.get_logger().info(f'直行距离: {self.forward_distance:.2f} m')
        self.get_logger().info(f'行间距: {self.row_spacing:.3f} m')
        self.get_logger().info(f'总行数: {self.total_rows}')
        self.get_logger().info(f'当前行数: {self.row_count}/{self.total_rows}')
        self.get_logger().info(f'转向参数:')
        self.get_logger().info(f'  - 目标容差: {self.yaw_tolerance_deg:.1f}°')
        self.get_logger().info(f'  - 最大角速度: {self.max_angular_speed:.2f} rad/s ({math.degrees(self.max_angular_speed):.1f}°/s)')
        self.get_logger().info(f'  - PID参数: KP={self.angular_kp:.2f}, KI={self.angular_ki:.3f}, KD={self.angular_kd:.2f}')
        
        # 调试计数器
        self.debug_counter = 0
        self.debug_interval = 20  # 每20个控制周期输出一次调试信息

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation

        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def get_forward_yaw(self):
        if self.row_count % 2 == 0:
            return self.base_yaw
        else:
            return self.normalize_angle(self.base_yaw + math.pi)

    def get_shift_yaw(self):
        # 横移方向改为 base_yaw - 90°（右转）
        return self.normalize_angle(self.base_yaw - math.pi / 2.0)

    def prepare_turn(self):
        if self.current_yaw is None or self.base_yaw is None:
            return

        if self.turn_step == 1:
            # 长边结束后，转到横移方向
            self.target_yaw = self.get_shift_yaw()

        elif self.turn_step == 2:
            # 横移结束后，转到下一条长边方向
            next_row = self.row_count + 1
            if next_row % 2 == 0:
                self.target_yaw = self.base_yaw
            else:
                self.target_yaw = self.normalize_angle(self.base_yaw + math.pi)

        self.get_logger().info(
            f'开始转弯: 当前yaw={math.degrees(self.current_yaw):.1f}°, '
            f'目标yaw={math.degrees(self.target_yaw):.1f}°'
        )

        self.state = 'TURN'
        self.reset_timer()

    def yaw_hold_cmd(self):
        if self.current_yaw is None or self.straight_yaw is None:
            return 0.0

        yaw_error = self.normalize_angle(self.straight_yaw - self.current_yaw)
        angular_cmd = self.angular_kp_straight * yaw_error

        if angular_cmd > self.max_straight_angular_speed:
            angular_cmd = self.max_straight_angular_speed
        elif angular_cmd < -self.max_straight_angular_speed:
            angular_cmd = -self.max_straight_angular_speed

        return angular_cmd
    
    # 移除复杂的误差补偿函数
    # 简化控制逻辑，避免死循环

    def turn_cmd(self):
        if self.current_yaw is None or self.target_yaw is None:
            return None
            
        yaw_error = self.normalize_angle(self.target_yaw - self.current_yaw)

        # 检查是否达到目标
        if abs(yaw_error) <= self.yaw_tolerance:
            # 简单重置PID状态
            self.integral_sum = 0.0  # 重置积分项
            self.last_error = 0.0    # 重置上次误差
            return None

        # 计算PID控制
        # 1. 比例项
        p_term = self.angular_kp * yaw_error
        
        # 2. 积分项（带抗饱和）
        self.integral_sum += yaw_error * 0.05  # 0.05是控制周期
        # 积分限幅
        if self.integral_sum > self.integral_max:
            self.integral_sum = self.integral_max
        elif self.integral_sum < self.integral_min:
            self.integral_sum = self.integral_min
        i_term = self.angular_ki * self.integral_sum
        
        # 3. 微分项
        d_error = yaw_error - self.last_error
        d_term = self.angular_kd * d_error / 0.05  # 除以控制周期
        self.last_error = yaw_error
        
        # 4. 合成PID输出
        angular_cmd = p_term + i_term + d_term
        
        # 5. 速度规划（梯形速度曲线）
        if abs(yaw_error) < self.ramp_distance:
            # 接近目标时减速
            ramp_factor = abs(yaw_error) / self.ramp_distance
            angular_cmd *= max(ramp_factor, self.min_ramp_speed)
        
        # 6. 输出限幅
        if angular_cmd > self.max_angular_speed:
            angular_cmd = self.max_angular_speed
        elif angular_cmd < -self.max_angular_speed:
            angular_cmd = -self.max_angular_speed
            
        # 7. 去除最小速度限制，避免抖动
        # 不再强制设置最小角速度，让PID自然收敛到0
        
        return angular_cmd

    def set_blower(self, on_off):
        if not self.blower_available:
            return

        self.get_logger().info(f'Calling set_blower: {on_off}')

        request = SetBool.Request()
        request.data = on_off

        future = self.blower_client.call_async(request)
        future.add_done_callback(
            lambda f: self.get_logger().info(
                f'Blower {"ON" if on_off else "OFF"} command sent'
            )
        )

    def signal_handler(self, sig, frame):
        self.get_logger().info('Received Ctrl+C, shutting down...')
        self.cleanup()
        sys.exit(0)

    def cleanup(self):
        if self.cleaned_up:
            return

        self.cleaned_up = True
        self.stop_robot()

        try:
            self.set_blower(False)
            self.get_logger().info('Blower turned OFF')
        except Exception as e:
            self.get_logger().error(f'Failed to turn off blower: {e}')

    def elapsed_time(self):
        now = self.get_clock().now()
        return (now - self.action_start_time).nanoseconds / 1e9

    def reset_timer(self):
        self.action_start_time = self.get_clock().now()

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        cmd = Twist()

        # =========================
        # 等待 odom
        # =========================
        if self.state == 'WAIT_ODOM':
            self.stop_robot()

            if self.current_yaw is not None:
                self.base_yaw = self.current_yaw
                self.straight_yaw = self.base_yaw

                self.get_logger().info(
                    f'已收到 /odom，开始弓字型运动，base_yaw={math.degrees(self.base_yaw):.1f}°'
                )

                self.state = 'FORWARD'
                self.reset_timer()
            else:
                return

        # =========================
        # 长边直行
        # =========================
        elif self.state == 'FORWARD':
            if self.elapsed_time() < self.forward_time:
                cmd.linear.x = self.linear_speed
                cmd.angular.z = self.yaw_hold_cmd()
            else:
                self.stop_robot()
                self.state = 'PAUSE_AFTER_FORWARD'
                self.reset_timer()

        # =========================
        # 长边后停顿
        # =========================
        elif self.state == 'PAUSE_AFTER_FORWARD':
            self.stop_robot()

            if self.elapsed_time() >= self.pause_time:
                if self.row_count >= self.total_rows - 1:
                    self.state = 'DONE'
                    return

                self.turn_step = 1
                self.prepare_turn()

        # =========================
        # yaw 闭环转弯
        # =========================
        elif self.state == 'TURN':
            if self.current_yaw is None or self.target_yaw is None:
                self.stop_robot()
                return

            angular_cmd = self.turn_cmd()

            if angular_cmd is not None:
                cmd.angular.z = angular_cmd
                
                # 调试输出
                self.debug_counter += 1
                if self.debug_counter >= self.debug_interval:
                    yaw_error = self.normalize_angle(self.target_yaw - self.current_yaw)
                    self.get_logger().info(
                        f'转向中: 误差={math.degrees(yaw_error):.1f}°, '
                        f'命令={angular_cmd:.3f} rad/s, '
                        f'积分={self.integral_sum:.3f}'
                    )
                    self.debug_counter = 0
            else:
                self.stop_robot()
                # 输出最终误差
                final_error = self.normalize_angle(self.target_yaw - self.current_yaw)
                self.get_logger().info(
                    f'转弯完成，当前yaw={math.degrees(self.current_yaw):.1f}°, '
                    f'目标yaw={math.degrees(self.target_yaw):.1f}°, '
                    f'最终误差={math.degrees(final_error):.2f}°'
                )
                self.state = 'PAUSE_AFTER_TURN'
                self.reset_timer()

        # =========================
        # 转弯后停顿
        # =========================
        elif self.state == 'PAUSE_AFTER_TURN':
            self.stop_robot()

            if self.elapsed_time() >= self.pause_time:
                if self.turn_step == 1:
                    self.straight_yaw = self.get_shift_yaw()
                    self.state = 'SHIFT'
                    self.reset_timer()

                elif self.turn_step == 2:
                    self.row_count += 1
                    self.straight_yaw = self.get_forward_yaw()
                    self.state = 'FORWARD'
                    self.reset_timer()
                    
                    # 打印当前行数进度
                    self.get_logger().info(f'开始第 {self.row_count+1}/{self.total_rows} 行直行')

        # =========================
        # 横移行间距
        # =========================
        elif self.state == 'SHIFT':
            if self.elapsed_time() < self.shift_time:
                cmd.linear.x = self.shift_speed
                cmd.angular.z = self.yaw_hold_cmd()
            else:
                self.stop_robot()
                self.turn_step = 2
                self.prepare_turn()

        # =========================
        # 完成
        # =========================
        elif self.state == 'DONE':
            self.stop_robot()
            self.get_logger().info('弓字型覆盖完成')
            self.get_logger().info(f'总计完成: {self.total_rows}/{self.total_rows} 行')
            self.get_logger().info(f'总行数进度: 100%')
            self.cleanup()
            self.timer.cancel()
            rclpy.shutdown()
            return

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = BowTurnController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt received')
    finally:
        node.cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()