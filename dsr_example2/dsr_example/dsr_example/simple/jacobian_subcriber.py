import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import numpy as np

class JacobianSubcriber(Node):
    def __init__(self):
        super().__init__("jacobian_subscriber")
        self.subscription = self.create_subscription(
            Float64MultiArray,
            '/jacobian',
            self.callback,
            10
        )
    
    def callback(self,msg):
        rows = msg.layout.dim[0].size
        cols = msg.layout.dim[1].size
        data = np.array(msg.data).reshape(rows,cols)
        self.get_logger().info(f'already get jacobian:\n{data}\n')

def main():
    rclpy.init()
    node = JacobianSubcriber()
    rclpy.spin(node)
    node.destory_node()
    rcply.shutdown()

if __name__ == '__main__':
    main()