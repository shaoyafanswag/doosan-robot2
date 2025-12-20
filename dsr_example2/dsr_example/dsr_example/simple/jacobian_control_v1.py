import rclpy
from rclpy.node import Node
import numpy as np
from std_msgs.msg import Float32MultiArray, Float64MultiArray
from sensor_msgs.msg import JointState
from rclpy.executors import MultiThreadedExecutor

# =============================
# Doosan M1013 实时雅各比速度控制（完全修复版）
# =============================

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m1013"

import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

CONTROL_RATE = 50.0
DT = 1.0 / CONTROL_RATE
MAX_JOINT_SPEED = 1.0
DAMPING_MIN = 0.001
DAMPING_MAX = 0.1
FILTER_TAU = 0.05


class JacobianVelocityController(Node):
    def __init__(self, shared_node):
        super().__init__('jacobian_velocity_controller')

        # Doosan 要求绑定的主 node
        self.shared_node = shared_node

        self.latest_jacobian = None
        self.joint_rad = None
        self.joint_vel = None

        self.cmd_cartesian = np.zeros(6)
        self.cmd_cartesian_filtered = np.zeros(6)

        # 订阅输入
        self.create_subscription(Float64MultiArray, '/jacobian', self.cb_jacobian, 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint_states, 10)
        self.create_subscription(Float32MultiArray, '/cartesian_velocity', self.cb_cartesian_velocity, 10)

        # 定时器
        self.create_timer(1.0, self.timer_status)
        self.create_timer(DT, self.control_loop)

        # DSR 控制接口
        from DSR_ROBOT2 import set_velj, movej, posj, get_current_rotm
        self.set_velj = set_velj
        self.movej = movej
        self.posj = posj
        self.get_current_rotm = get_current_rotm

        self.get_logger().info("Jacobian 控制器已启动（完全修复版）")

    # ====================================
    # 回调函数
    # ====================================
    def cb_jacobian(self, msg):
        rows = msg.layout.dim[0].size
        cols = msg.layout.dim[1].size
        self.latest_jacobian = np.array(msg.data).reshape(rows, cols)

    def cb_joint_states(self, msg):
        self.joint_rad = np.array(msg.position)
        if len(msg.velocity) > 0:
            self.joint_vel = np.array(msg.velocity)

    def cb_cartesian_velocity(self, msg):
        if len(msg.data) == 6:
            self.cmd_cartesian = np.array(msg.data)

    # ====================================
    # 工具函数
    # ====================================
    def damped_pinv(self, J):
        U, S, Vt = np.linalg.svd(J, full_matrices=False)
        s_min = np.min(S)
        lam = float(np.clip((0.1 - s_min) * 2.0, DAMPING_MIN, DAMPING_MAX))
        Sd = S / (S**2 + lam**2)
        return (Vt.T * Sd) @ U.T

    def low_pass(self, x_prev, x):
        a = DT / (FILTER_TAU + DT)
        return (1 - a) * x_prev + a * x

    # ====================================
    # 控制循环
    # ====================================
    def control_loop(self):
        if self.latest_jacobian is None or self.joint_rad is None:
            return

        # --- 低通滤波 ---
        self.cmd_cartesian_filtered = self.low_pass(self.cmd_cartesian_filtered, self.cmd_cartesian)

        vel_tool = self.cmd_cartesian_filtered

        # --- 工具坐标 → 基坐标 ---
        R = None
        try:
            R_list = self.get_current_rotm()
            if R_list is not None:
                R = np.array(R_list)
        except:
            pass

        if R is not None and R.shape == (3, 3):
            v = R @ vel_tool[0:3]
            w = R @ vel_tool[3:6]
            vel_base = np.hstack((v, w))
        else:
            vel_base = vel_tool

        # --- 若速度几乎为0，停止 ---
        if np.all(np.abs(vel_base) < 1e-6):
            self.set_velj([0.0] * self.joint_rad.size)
            return

        J = self.latest_jacobian
        Jp = self.damped_pinv(J)
        dq_dot = Jp @ vel_base

        dq_dot = np.clip(dq_dot, -MAX_JOINT_SPEED, MAX_JOINT_SPEED)

        # --- 输出关节速度 ---
        try:
            self.set_velj(dq_dot.tolist())   # rad/s
        except:
            self.set_velj(np.degrees(dq_dot).tolist())

    # ====================================
    # 状态输出
    # ====================================
    def timer_status(self):
        self.get_logger().info("--- 控制器状态 ---")
        if self.joint_rad is not None:
            self.get_logger().info(f"关节角度(deg): {np.degrees(self.joint_rad)}")
        self.get_logger().info(f"指令速度: {self.cmd_cartesian_filtered}")


# =========================================================
# main：Doosan 初始化完整修复版
# =========================================================

def main(args=None):
    rclpy.init(args=args)

    # Doosan 主 node（必须先创建）
    node_main = rclpy.create_node('dsr_main_node')

    # 注入 Doosan
    DR_init.__dsr__node = node_main

    # 导入 DSR（此时不会失败）
    from DSR_ROBOT2 import set_robot_mode, ROBOT_MODE_AUTONOMOUS
    from DSR_ROBOT2 import set_velx, set_velj

    # 设置 Autonomous 模式
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)

    # 激活速度控制通道（非常关键！）
    set_velx(30, 20)                  # 激活笛卡尔速度控制接口
    set_velj([0, 0, 0, 0, 0, 0])      # 激活关节速度控制接口

    # 创建控制器节点
    controller = JacobianVelocityController(node_main)

    executor = MultiThreadedExecutor()
    executor.add_node(controller)
    executor.add_node(node_main)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            controller.destroy_node()
            node_main.destroy_node()
        except:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()