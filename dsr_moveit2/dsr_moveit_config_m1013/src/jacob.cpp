#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_state/conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense> // 引入 Eigen 库以处理矩阵
#include <sstream>      // 新增：用于将 Eigen 矩阵格式化为字符串

int main(int argc, char** argv)
{
  // 初始化 ROS 2
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("get_jacobian_node", node_options);

  // 确保MoveGroupInterface能够连接到MoveIt 2节点
  // !!! 重要：将 "arm" 替换为您的Doosan M1013机械臂的实际规划组名称。
  //      通常在您的MoveIt 2配置包的SRDF文件中定义，例如 "arm", "manipulator", 或 "m1013_arm" 等。
  static const std::string PLANNING_GROUP = "arm"; // <--- 请根据您的机器人配置修改这里！
  moveit::planning_interface::MoveGroupInterface move_group_interface(node, PLANNING_GROUP);

  // 等待 MoveGroupInterface 初始化完成
  RCLCPP_INFO(node->get_logger(), "Waiting for MoveGroupInterface to initialize...");
  // 可以在这里添加一个小的延迟或检查，以确保MoveGroupInterface已准备就绪

  // 获取当前机器人状态
  // 这一步会从move_group节点获取机械臂的当前关节位置
  moveit::core::RobotStatePtr current_state = move_group_interface.getCurrentState();
  if (!current_state)
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to get current robot state. Is move_group node running?");
    rclcpp::shutdown();
    return 1;
  }

  // 获取末端执行器链接的名称
  const moveit::core::LinkModel* end_effector_link =
      current_state->getLinkModel(move_group_interface.getEndEffectorLink());

  if (!end_effector_link)
  {
    RCLCPP_ERROR(node->get_logger(), "Could not find end effector link: %s", move_group_interface.getEndEffectorLink().c_str());
    rclcpp::shutdown();
    return 1;
  }

  // 获取机械臂的 JointModelGroup
  const moveit::core::JointModelGroup* joint_model_group =
      current_state->getJointModelGroup(PLANNING_GROUP);

  if (!joint_model_group)
  {
      RCLCPP_ERROR(node->get_logger(), "Could not find JointModelGroup for planning group: %s", PLANNING_GROUP.c_str());
      rclcpp::shutdown();
      return 1;
  }

  // 计算雅可比矩阵
  Eigen::MatrixXd jacobian;
  // bool getJacobian(const JointModelGroup* group, const LinkModel* link, const Eigen::Vector3d& reference_point_position, Eigen::MatrixXd& jacobian, bool compute_zeros) const
  current_state->getJacobian(joint_model_group,
                              end_effector_link,
                              Eigen::Vector3d(0.0, 0.0, 0.0), // 在末端执行器坐标系中的参考点 (x, y, z)
                              jacobian,
                              true); // 最后一个参数 compute_zeros: 如果为 true，则计算雅可比矩阵中不影响末端执行器速度的关节（通常为 0）

  // 打印雅可比矩阵
  std::stringstream ss; // 创建一个 stringstream 对象
  ss << jacobian.format(Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ", ", "\n", "[", "]")); // 将格式化后的矩阵输出到 stringstream
  RCLCPP_INFO(node->get_logger(), "Jacobian matrix for end effector link '%s' at reference point (0,0,0):\n%s",
              end_effector_link->getName().c_str(),
              ss.str().c_str()); // 从 stringstream 获取 std::string，再调用 c_str()

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
