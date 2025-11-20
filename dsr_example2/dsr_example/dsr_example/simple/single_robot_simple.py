import rclpy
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

class JointStateListener(Node):
    def __init__(self):
        super().__init__('joint_state_listener')
        self.subscription = self.create_subscription(
            JointState,                # 消息类型
            '/Joint_Command',             # 话题名字
            self.listener_callback,     # 回调函数
            1                          # QoS 队列大小
        )
        
        self.subscription  # 只是为了防止警告（未使用的变量）

    def listener_callback(self, msg):
        
        global move_command
        global posCom
        move_command = JointState()
        posCom = msg
        print(msg)
        self.get_logger().info(f'Received move_command:{msg} ')


logger = get_logger('single_robot_simple_logger')

posCom = JointState()

posCom.position = [-0.18997128307819366, 0.42993590235710144,  1.8833684921264648, -0.33873915672302246, -0.4589076340198517,  1.7722948789596558]
# def command_callback(msg):
#     global posCom
#     global stop_requested
#     logger.info(f"Received command: {msg}")
#     print('OK')
#     posCom = msg

def main(args=None):
        rclpy.init(args=args)

        node = rclpy.create_node('single_robot_simple_py', namespace=ROBOT_ID)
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

        # jo0 = [-0.1022076,   0.53206241,  2.16850189, -0.08979119, -1.16250995,  1.54588184] #origin
        # tes0 = posj(jo0[0]*360/(2*3.1415926), jo0[1]*360/(2*3.1415926), jo0[2]*360/(2*3.1415926), jo0[3]*360/(2*3.1415926), jo0[4]*360/(2*3.1415926), jo0[5]*360/(2*3.1415926))
        # movej(tes0, vel=10, acc=10)

        

        set_velx(30, 20)    # set global task speed : 30(mm/sec), 20(deg/sec)
        set_accx(60, 40)    # set global task speed : 60(mm/sec2), 40(deg/sec2)

        velx = [50, 50]
        accx = [100, 100]

        p1= posj(0,0,0,0,0,0)                    #joint
        print(p1)
        p2= posj(0.0, 0.0, 90.0, 0.0, 90.0, 0.0) #joint

        x1= posx(400, 500, 800.0, 0.0, 180.0, 0.0) #task
        x2= posx(400, 500, 500.0, 0.0, 180.0, 0.0) #task

        c1 = posx(559,434.5,651.5,0,180,0)
        c2 = posx(559,434.5,251.5,0,180,0)


        q0 = posj(0,0,0,0,0,0)
        q1 = posj(10, -10, 20, -30, 10, 20)
        q2 = posj(25, 0, 10, -50, 20, 40) 
        q3 = posj(50, 50, 50, 50, 50, 50) 
        q4 = posj(30, 10, 30, -20, 10, 60)
        q5 = posj(20, 20, 40, 20, 0, 90)
        qlist = [q0, q1, q2, q3, q4, q5]

        x1 = posx(600, 600, 600, 0, 175, 0)
        x2 = posx(600, 750, 600, 0, 175, 0)
        x3 = posx(150, 600, 450, 0, 175, 0)
        x4 = posx(-300, 300, 300, 0, 175, 0)
        x5 = posx(-200, 700, 500, 0, 175, 0)
        x6 = posx(600, 600, 400, 0, 175, 0)
        xlist = [x1, x2, x3, x4, x5, x6]


        X1 =  posx(370, 670, 650, 0, 180, 0)
        X1a = posx(370, 670, 400, 0, 180, 0)
        X1a2= posx(370, 545, 400, 0, 180, 0)
        X1b = posx(370, 595, 400, 0, 180, 0)
        X1b2= posx(370, 670, 400, 0, 180, 0)
        X1c = posx(370, 420, 150, 0, 180, 0)
        X1c2= posx(370, 545, 150, 0, 180, 0)
        X1d = posx(370, 670, 275, 0, 180, 0)
        X1d2= posx(370, 795, 150, 0, 180, 0)


        seg11 = posb(DR_LINE, X1, radius=20)
        seg12 = posb(DR_CIRCLE, X1a, X1a2, radius=21)
        seg14 = posb(DR_LINE, X1b2, radius=20)
        seg15 = posb(DR_CIRCLE, X1c, X1c2, radius=22)
        seg16 = posb(DR_CIRCLE, X1d, X1d2, radius=23)
        b_list1 = [seg11, seg12, seg14, seg15, seg16]

        # node1 = JointStateListener()
        # rclpy.spin_once(node1, timeout_sec = 111111)
	
        jo0 = [-0.1022076,   0.1,  0.16850189, -0.08979119, -0.16250995,  0.54588184] #origin
        
        tes0 = posj(jo0[0]*360/(2*3.1415926), jo0[1]*360/(2*3.1415926), jo0[2]*360/(2*3.1415926), jo0[3]*360/(2*3.1415926), jo0[4]*360/(2*3.1415926), jo0[5]*360/(2*3.1415926))
        #movej(tes0, vel=20, acc=20)

        # jo1 = [0.72582023, 0.74297399, 1.42492765, 1.99651356, 1.28168017, 0.        ]
        # tes1 = posj(jo1[0]*360/(2*3.1415926), jo1[1]*360/(2*3.1415926), jo1[3]*360/(2*3.1415926), jo1[4]*360/(2*3.1415926), jo1[2]*360/(2*3.1415926), jo1[5]*360/(2*3.1415926))
        # movej(tes1, vel=10, acc=10)

        # jo2 = [0.77849559, 2.11356395, 0.9398186,  1.8947723,  1.88490148, 0.        ]
        # tes2 = posj(jo2[0]*360/(2*3.1415926), jo2[1]*360/(2*3.1415926), jo2[3]*360/(2*3.1415926), jo2[4]*360/(2*3.1415926), jo2[2]*360/(2*3.1415926), jo2[5]*360/(2*3.1415926))
        # movej(tes2, vel=10, acc=10)
        
        # pst1 = posj(posCom.position[0]*360/(2*3.1415926),posCom.position[1]*360/(2*3.1415926),posCom.position[2]*360/(2*3.1415926),posCom.position[3]*360/(2*3.1415926),
        #         posCom.position[4]*360/(2*3.1415926), posCom.position[5]*360/(2*3.1415926))
        # movej(pst1, vel=10, acc=10)
        
        
        node1 = JointStateListener()
        
        print('rclpy.ok:',rclpy.ok())
        while rclpy.ok():
                # pst1 = posj(posC`om.position[0]*360/(2*3.1415926),posCom.position[1]*360/(2*3.1415926),posCom.position[2]*360/(2*3.1415926),posCom.position[3]*360/(2*3.1415926),
                # posCom.position[4]*360/(2*3.1415926), posCom.position[5]*360/(2*3.1415926))
                
                #rclpy.spin_once(node1)
                rclpy.spin_once(node)

                '''pst1 = posj(posCom.position[0]*360/(2*3.1415926),posCom.position[1]*360/(2*3.1415926),posCom.position[2]*360/(2*3.1415926),posCom.position[3]*360/(2*3.1415926),
                posCom.position[4]*360/(2*3.1415926), posCom.position[5]*360/(2*3.1415926))
                pst1 = posj([-11.7,6.58,133.05,-15.61,-51.74,100.12])
                movej(pst1, vel=20, acc=20)
               
                movej(pst2, vel=20, acc=20)
                
                pst3 = posj([-13.59,37.1,102.92,-15.61,-50.2,100.12])
                
                movej(pst3, vel=20, acc=20)
                
                pst4 = posj([-13.02,43.31,94.02,-15.61,-50.01,100.12])
                
                movej(pst4, vel=20, acc=20)
                
                pst5 = posj([-9.88,43.23,94.69,-15.62,-50.01,100.12])
                
                movej(pst5, vel=20, acc=20)
                
                pst6 = posj([-11.5,36.13,105.32,-16.02,-50.02,100.11])
                
                movej(pst6, vel=20, acc=20)    
                pst2 = posj([-13.7,21.54,115.56,-15.61,-50.0,100.12])'''
               
                #ps1=posx(0.0,0.0,2000.0,0.0,0,0.0)
                #movel(ps1,200,300)
                
                print('now excute movej')
                pos0=posj(0,45,0,0,45,0)
                movej(pos0,v=30,a=20)
                pos1=posj(100,45,0,0,45,0)
                movej(pos1,v=30,a=20)
                pos2=posj(200,45,0,0,45,0)
                movej(pos2,v=30,a=20)
                print('movej finished!')
             
                # movec(c1, c2, velx, accx)

                # movesj(qlist, vel=100, acc=100)

                # movesx(xlist, vel=100, acc=100)

                # move_spiral(rev=9.5,rmax=20.0,lmax=50.0,time=20.0,axis=DR_AXIS_Z,ref=DR_TOOL)
                
                # move_periodic(amp =[10,0,0,0,30,0], period=1.0, atime=0.2, repeat=5, ref=DR_TOOL)
                
                # moveb(b_list1, vel=150, acc=250, ref=DR_BASE, mod=DR_MV_MOD_ABS)
                pass
                # movej(p1, vel=100, acc=100)

        print('good bye!')
        rclpy.shutdown()

if __name__ == "__main__":
        main()

