#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_py.core import RobotState
from ament_index_python.packages import get_package_share_directory
import os

# 定义机器人模型和规划组
ROBOT_MODEL_PACKAGE = "dsr_moveit_config_m1013"
PLANNING_GROUP = "manipulator" # 替换为您的 MoveIt! 规划组名称

class JacobianPublisher(Node):

    def __init__(self):
        super().__init__('jacobian_publisher')

        # 1. 加载机器人模型
        robot_description_path = os.path.join(
            get_package_share_directory(ROBOT_MODEL_PACKAGE), 'config', 'm1013.urdf'
        )
        robot_description_semantic_path = os.path.join(
            get_package_share_directory(ROBOT_MODEL_PACKAGE), 'config', 'm1013.srdf'
        )

        # 从文件加载模型，这是在不依赖参数服务器的情况下加载模型的方法
        with open(robot_description_path, 'r') as f:
            robot_description = f.read()
        with open(robot_description_semantic_path, 'r') as f:
            robot_description_semantic = f.read()

        self.robot_state = RobotState(robot_description, robot_description_semantic)

        # 2. 获取规划组对象
        self.joint_model_group = self.robot_state.get_joint_model_group(PLANNING_GROUP)
        self.end_effector_link = self.joint_model_group.get_end_effector_link()

        # 3. 订阅 /joint_states 话题
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10  # QoS 队列深度
        )
        self.get_logger().info(f"Subscribed to '/joint_states' topic.")

    def joint_state_callback(self, msg):
        """当收到新的关节状态消息时执行此回调函数"""
        try:
            # 4. 根据收到的关节状态更新机器人状态
            self.robot_state.set_joint_group_positions(self.joint_model_group, msg.position)

            # 5. 计算雅可比矩阵
            jacobian = self.robot_state.get_jacobian(joint_group_name=PLANNING_GROUP, end_effector_name=self.end_effector_link)

            # 6. 输出雅可比矩阵
            self.get_logger().info(f"Current Jacobian Matrix:\n{jacobian}\n")

        except Exception as e:
            self.get_logger().error(f"Failed to calculate Jacobian: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = JacobianPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()