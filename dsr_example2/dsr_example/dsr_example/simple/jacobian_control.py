import rclpy
from rclpy.node import Node
import numpy as np
from std_msgs.msg import Float64MultiArray,Float32MultiArray
import os
import sys

from rclpy.logging import get_logger
from sensor_msgs.msg import JointState

from rclpy.node import Node

from rclpy.executors import MultiThreadedExecutor

# for single robot
ROBOT_ID   = "dsr01"
ROBOT_MODEL= "m1013"

move_command = JointState()

import DR_init
DR_init.__dsr__id   = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

class Jacobian_Control(Node):
    def __init__(self):
        #订阅/jacobian
        super().__init__("Jacobian_Control")

        self.JOINT_NAMES_IN_ORDER = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5',
            'joint_6'
        ]
        self.NUM_JOINTS = len(self.JOINT_NAMES_IN_ORDER)

        self.joint = None
        self.joint_rad = None 
        self.latest_jacobian = None
        #self.joint_velocity = None
        
        self.cartesian_vel_command = np.zeros(6)

        self.dt=0.05#50hz
        

        self.jacobian_subscription = self.create_subscription(
            Float64MultiArray,
            '/jacobian',
            self.jacobian_callback,
            10
        )
        
        #订阅/joint_states
        self.joint_subscription = self.create_subscription(
            JointState,
            '/dsr01/joint_states',#对rviz订阅就是/dsr01/joint_states如果是moveit就是/joint_states
            self.joint_callback,
            10
        )

        self.cart_vel_subcription = self.create_subscription(
            Float32MultiArray,
            '/cartesian_velocity',
            self.cartesian_velocity_callback,
            10
        )#增加对cartesian_velocity的节点订阅

        self.create_timer(1, self.timer_callback)#输出 改到1hz
        self.create_timer(self.dt/2,self.control_timer)#慢慢控制运动
        self.get_logger().info('already get jacobian and joint states timecallback is ready')

    def jacobian_callback(self,msg):
        #print('jacobian_callback is running')
        self.get_logger().info('jacobian_callback is running')
        rows = msg.layout.dim[0].size
        cols = msg.layout.dim[1].size
        self.latest_jacobian = np.array(msg.data).reshape(rows,cols)
        self.get_logger().info(f"latest jacobian is{self.latest_jacobian}")

    def joint_callback(self,msg):
        #print('joint_callback is running')
        self.get_logger().info('joint_callback is running')

        if len(msg.name)!= self.NUM_JOINTS:
            self.get_logger().warn(f'jointstates received {len(msg.name)} joints,excepted {self.NUM_JOINTS}')
            return
        
        name_to_index = {name:i for i,name in enumerate(msg.name)}

        ordered_positions = np.zeros(self.NUM_JOINTS)
        #ordered_velocitied = np.zeros(self.NUM_JOINTS)

        success=True

        for i,desired_name in enumerate(self.JOINT_NAMES_IN_ORDER):
            if desired_name in name_to_index:
                received_index = name_to_index[desired_name]
                ordered_positions[i] = msg.position[received_index]
            else:
                self.get_logger().info(f'joint {desired_name} not found in joint_states msg')
                success = False
                break
        
        if success:
            self.joint_rad = ordered_positions
            self.joint = np.degrees(self.joint_rad)
            

    def cartesian_velocity_callback(self,msg):
        #print("catesian_vel is running")
        if len(msg.data)==6:
            self.cartesian_vel_command = np.array(msg.data)
        else:
            self.get_logger().warn(f"wrong velocity dimension :{len(msg.data)}")

    def timer_callback(self):
        self.get_logger().info('====latest data====')

        if self.latest_jacobian is not None:
            self.get_logger().info(f'Jacobian is(nparray){self.latest_jacobian}')
        
        if self.joint is not None:
            self.get_logger().info(f'Joint(nparray):{self.joint}')
            #self.get_logger().info(f'Joint velocity(nparray):{self.joint_velocity}')

        if self.cartesian_vel_command is not None:
            self.get_logger().info(f'Cartesian_vel_ is {self.cartesian_vel_command}')
        self.get_logger().info('===============')


    
    def control_timer(self):

        try:
            from DSR_ROBOT2 import movej,posj,get_current_rotm,amovej,speedj
        except ImportError:
            return

        if self.latest_jacobian is None or self.joint is None:
            return

        if self.latest_jacobian is None or self.joint_rad is None:
            return   

        R_list = get_current_rotm()
        if R_list is None:
            self.get_logger().info("rotation matrix is None!!")
            return
        
        R = np.array(R_list)
        
        vel_tool_input = self.cartesian_vel_command

        v_tool_xyz = vel_tool_input[0:3]
        w_tool_xyz = vel_tool_input[3:6]

        v_base_xyz = np.dot(R,v_tool_xyz)
        w_base_xyz = np.dot(R,w_tool_xyz)

        vel_base = np.hstack((v_base_xyz,w_base_xyz))

        # if np.all(np.abs(vel_base) <1e-5):
        #     self.get_logger().info(f"{ROBOT_ID} is staying still!")
        #     return
        
        try:
            J = self.latest_jacobian
            rows, cols = J.shape

            J_sacled = J.copy()

            lambda_val = 0.05  
            lambda_sq = lambda_val**2 

            J_pinv = J.T @ np.linalg.inv(J @ J.T + lambda_sq * np.eye(rows)) 

            # 3. 计算关节速度和位置增量
            dq_dot = np.dot(J_pinv,vel_base) #deg/s
           
            dq_rad = dq_dot * self.dt
            self.get_logger().info(f'dq_rad is {dq_rad}')
            target_rad = self.joint_rad + dq_rad
            
            target_deg = np.degrees(target_rad).tolist()

            target_posj = posj(target_deg)
            self.get_logger().info(f"target_posj is{target_posj}")
            v_joint = np.degrees(dq_dot)
            v_joint = [abs(x/self.dt) for x in v_joint]
            # self.get_logger().info(f"v_joint is {v_joint}")
            #movej_result = movej(target_posj,vel = v_joint,acc = 100)
            self.get_logger().info(f"current frequency is {1/self.dt} hz")
            speedj(v_joint,acc=100,time=self.dt)
            #out = amovej(target_posj,vel=v_joint,acc=100,radius=0.5 )
            #movej(target_posj,time = self.dt)
            #self.get_logger().info("excuting movej!")
            #self.get_logger().info(f"movej result is{movej_result}")
        except Exception as e:
            self.get_logger().info(f"Control Error: {e}")



logger = get_logger('jacobian_control_logger')

def main(args=None):
    rclpy.init(args=args)

    node = rclpy.create_node('jacobian_control_py', namespace=ROBOT_ID)
    #node_2 = Jacobian_Control()
    DR_init.__dsr__node = node
    


    try:
            from DSR_ROBOT2 import print_ext_result, movej, movejx, movesj, movesx, movel, movec, move_periodic, move_spiral, moveb, set_velx, set_accx, set_robot_mode,set_velj,speedj
            from DSR_ROBOT2 import posj, posx, posb
            from DSR_ROBOT2 import DR_LINE, DR_CIRCLE, DR_BASE, DR_TOOL, DR_AXIS_X, DR_AXIS_Z, DR_MV_MOD_ABS, ROBOT_MODE_AUTONOMOUS
            # print_result("Import DSR_ROBOT2 Success!")
    except ImportError as e:
            print(f"Error importing DSR_ROBOT2 : {e}")
            return
        
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)

    node_2=Jacobian_Control()
    
    executor = MultiThreadedExecutor()
    executor.add_node(node_2)

    #set_velx(30, 20)
    #set_accx(60, 40)
    # rclpy.spin(node_2)
    # node_2.destroy_node()
    # rclpy.shutdown()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass    
    finally:
        node_2.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()

    
