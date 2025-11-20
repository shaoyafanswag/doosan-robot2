import rclpy
from rclpy.node import Node
import numpy as np
from std_msgs.msg import Float64MultiArray
import os
import sys

from rclpy.logging import get_logger
from sensor_msgs.msg import JointState

from rclpy.node import Node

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
        self.joint = None
        self.joint_velocity = None 
        self.latest_jacobian = None

        self.step = 0
        self.is_busy =False

        self.jacobian_subscription = self.create_subscription(
            Float64MultiArray,
            '/jacobian',
            self.jacobian_callback,
            10
        )
        
        #订阅/joint_states
        self.joint_subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )


        self.create_timer(0.1, self.timer_callback)
        self.create_timer(1,self.control_timer)
        self.get_logger().info('already get jacobian and joint states timecallback is ready')

    def jacobian_callback(self,msg):
        print('jacobian_callback is running')
        self.get_logger().info('jacobian_callback is running')
        rows = msg.layout.dim[0].size
        cols = msg.layout.dim[1].size
        self.latest_jacobian = np.array(msg.data).reshape(rows,cols)

    def joint_callback(self,msg):
        print('joint_callback is running')
        self.get_logger().info('joint_callback is running')
        self.joint_velocity = np.array(msg.velocity)
        joint_rad=np.array(msg.position)
        self.joint= np.degrees(joint_rad)

    def timer_callback(self):
        self.get_logger().info('====latest data====')

        if self.latest_jacobian is not None:
            self.get_logger().info(f'Jacobian is(nparray){self.latest_jacobian}')
        
        if self.joint is not None:
            self.get_logger().info(f'Joint(nparray):{self.joint}')
            self.get_logger().info(f'Joint velocity(nparray):{self.joint_velocity}')

        self.get_logger().info('===============')

    def control_timer(self):

        try:
            from DSR_ROBOT2 import movej,posj
        except ImportError:
            return

        if self.is_busy:
            return
        q0=posj(45  ,0  ,0  ,0  ,0 ,0 )
        q1=posj(45  ,90 ,0  ,0  ,0 ,0 )
        q2=posj(45  ,90 ,75 ,0  ,0 ,0 )
        qlist=[q0,q1,q2]
        if self.step<len(qlist):
            self.get_logger().info(f'executing movesj step{self.step}')
            movej(qlist[self.step],vel = 100, acc=100)
            self.step += 1
            if self.step==len(qlist):
                self.is_busy=True
        else:
            self.get_logger().info('all movej is finished')
            #如果想循环：
            #self.step = 0

logger = get_logger('jacobian_control_logger')

def main(args=None):
    rclpy.init(args=args)

    node = rclpy.create_node('jacobian_control_py', namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    


    try:
            from DSR_ROBOT2 import print_ext_result, movej, movejx, movesj, movesx, movel, movec, move_periodic, move_spiral, moveb, set_velx, set_accx, set_robot_mode
            from DSR_ROBOT2 import posj, posx, posb
            from DSR_ROBOT2 import DR_LINE, DR_CIRCLE, DR_BASE, DR_TOOL, DR_AXIS_X, DR_AXIS_Z, DR_MV_MOD_ABS, ROBOT_MODE_AUTONOMOUS
            # print_result("Import DSR_ROBOT2 Success!")
    except ImportError as e:
            print(f"Error importing DSR_ROBOT2 : {e}")
            return
        
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)

    node_2=Jacobian_Control()
    
    set_velx(30, 20)
    set_accx(60, 40)
    #while rclpy.ok():
        #rclpy.spin_once(node_2)



        #print('now excute movej')
        #pos0=posj(0,45,0,0,45,0)
        #movej(pos0,v=30,a=20)
        #print(f'current posj is{get_current_posj()}')
        #pos1=posj(100,45,0,0,45,0)
        #movej(pos1,v=30,a=20)
        #print(f'current posj is{get_current_posj()}')
        #pos2=posj(200,45,0,0,45,0)
        #movej(pos2,v=30,a=20)
        #print(f'current posj is{get_current_posj()}')
    rclpy.spin(node_2)
    node_2.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()

    
