import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import JointState
import numpy as np

# 导入 MoveIt Python 接口的必要模块
# 确保你的 MoveIt 2 版本与这些导入兼容
try:
    from moveit_py.core import RobotState
    from moveit_py.planning import PlanningSceneMonitor
except ImportError:
    print("Error: Could not import MoveIt 2 Python modules. "
          "Please ensure MoveIt 2 and moveit_py are correctly installed and sourced.")
    exit(1)

class JacobianCalculator(Node):

    def __init__(self):
        super().__init__('jacobian_calculator')
        self.get_logger().info("Jacobian Calculator Node Starting...")

        # 声明参数，这些参数通常由 MoveIt 启动文件提供
        # robot_description 通常是机械臂的 URDF 内容
        # planning_group_name 是你在 SRDF 中定义的机械臂运动学组的名称
        # end_effector_link 是你希望计算雅可比矩阵的末端连杆名称 (通常是法兰盘)
        self.declare_parameter('robot_description', '')
        self.declare_parameter('planning_group_name', 'arm') # Doosan 机械臂常见规划组名
        self.declare_parameter('end_effector_link', 'link_6') # Doosan 机械臂法兰盘连杆名

        self.robot_description = self.get_parameter('robot_description').get_parameter_value().string_value
        self.planning_group_name = self.get_parameter('planning_group_name').get_parameter_value().string_value
        self.end_effector_link = self.get_parameter('end_effector_link').get_parameter_value().string_value

        if not self.robot_description:
            self.get_logger().fatal("Parameter 'robot_description' is not set. Is MoveIt launched correctly?")
            rclpy.shutdown()
            return

        self.get_logger().info(f"Using Planning Group: '{self.planning_group_name}'")
        self.get_logger().info(f"Calculating Jacobian for Link: '{self.end_effector_link}'")

        # 用于存储最新的关节状态信息
        self.current_joint_states = None
        self.joint_state_sub = self.create_subscription(
            JointState,
            'joint_states',
            self.joint_state_callback,
            10 # QoS history depth
        )
        self.get_logger().info("Subscribing to '/joint_states' topic...")

        # PlanningSceneMonitor 用于获取机器人当前状态和雅可比计算
        # 它需要 MoveIt 相关的节点（如 move_group）正在运行，才能获取到机器人模型和关节状态
        self.psm = PlanningSceneMonitor(self, robot_description=self.robot_description)
        self.psm.start_scene_monitor()
        self.psm.start_state_monitor()
        self.psm.start_publish_planning_scene() # 启动发布规划场景，可以在 RViz 中看到
        self.get_logger().info("Planning Scene Monitor started. Waiting for robot state...")

        # 确保 PlanningSceneMonitor 已经加载了机器人状态
        if not self.psm.wait_for_current_robot_state(timeout=5.0): # 等待最多5秒
            self.get_logger().error("Timed out waiting for robot state from Planning Scene Monitor. "
                                    "Ensure MoveIt 2 is fully launched and publishing robot_description and joint_states.")
            rclpy.shutdown()
            return
        
        self.robot_state = self.psm.get_current_state()
        self.get_logger().info("Initial RobotState loaded successfully.")

        # 定时器，用于定期计算并打印雅可比矩阵
        # 每 1.0 秒执行一次 calculate_jacobian 方法
        self.timer = self.create_timer(1.0, self.calculate_jacobian)
        self.get_logger().info("Jacobian calculator initialized. Waiting for joint states to update...")

    def joint_state_callback(self, msg: JointState):
        """
        回调函数，处理接收到的关节状态消息。
        更新 PlanningSceneMonitor 中的机器人状态。
        """
        self.current_joint_states = msg

        # 当接收到新的关节状态时，更新 PlanningSceneMonitor 中的机器人状态
        # 这一步是关键，确保雅可比矩阵是基于当前真实的关节位置计算的
        if self.psm.get_current_state():
            # 获取规划组中所有关节的名称 (按照 SRDF 顺序)
            group_joint_names = self.robot_state.get_joint_model_group(self.planning_group_name).get_active_joint_model_names()
            
            # 从接收到的 JointState 消息中，根据名称匹配关节位置
            joint_position_map = dict(zip(msg.name, msg.position))
            
            # 过滤并按顺序获取规划组中关节的位置
            group_positions = []
            for name in group_joint_names:
                if name in joint_position_map:
                    group_positions.append(joint_position_map[name])
                else:
                    self.get_logger().warn(f"Joint '{name}' for planning group '{self.planning_group_name}' not found in current joint_states. Skipping update.")
                    return # 如果有缺失，则不更新状态，等待完整数据

            if len(group_positions) == len(group_joint_names):
                self.psm.get_current_state().set_joint_group_positions(self.planning_group_name, group_positions)
            else:
                self.get_logger().warn(f"Mismatched joint states count for planning group '{self.planning_group_name}'. "
                                        f"Expected {len(group_joint_names)}, got {len(group_positions)} from subscribed message.")


    def calculate_jacobian(self):
        """
        定时器回调函数，计算并打印雅可比矩阵。
        """
        if self.current_joint_states is None:
            # self.get_logger().info("Waiting for first joint states message...") # 避免频繁打印
            return

        # 再次获取最新的机器人状态，确保基于回调中更新的数据
        self.robot_state = self.psm.get_current_state()
        if not self.robot_state:
            self.get_logger().warn("Robot state not available from Planning Scene Monitor for Jacobian calculation.")
            return

        try:
            # 调用 MoveIt 的 RobotState 对象的方法来获取雅可比矩阵
            # get_jacobian(group_name, link_name)
            jacobian = self.robot_state.get_jacobian(self.planning_group_name, self.end_effector_link)

            if jacobian is not None:
                self.get_logger().info(f"\n--- Jacobian Matrix for {self.end_effector_link} (at current joint state) ---")
                # 使用 numpy.array2string 更好地格式化输出，控制精度
                self.get_logger().info(f"\n{np.array2string(jacobian, precision=6, suppress_small=True)}")
                self.get_logger().info(f"Shape: {jacobian.shape}")
                self.get_logger().info("-----------------------------------------------------------------")
            else:
                self.get_logger().error(f"Failed to compute Jacobian matrix. "
                                       f"Check if planning group '{self.planning_group_name}' or "
                                       f"end-effector link '{self.end_effector_link}' are correct/valid.")

        except Exception as e:
            self.get_logger().error(f"An error occurred during Jacobian calculation: {e}")

def main(args=None):
    rclpy.init(args=args)
    # 使用 MultiThreadedExecutor，因为 PlanningSceneMonitor 和订阅者在后台运行，
    # 可能需要多个线程来正确处理回调
    executor = MultiThreadedExecutor()
    node = JacobianCalculator()
    executor.add_node(node)

    try:
        executor.spin() # 保持节点运行，直到被中断
    except KeyboardInterrupt: # 允许通过 Ctrl+C 安全退出
        node.get_logger().info("Node interrupted by user. Shutting down...")
    except Exception as e:
        node.get_logger().error(f"Unhandled exception in main: {e}")
    finally:
        node.destroy_node() # 销毁节点
        rclpy.shutdown() # 关闭 ROS 2 上下文

if __name__ == '__main__':
    main()