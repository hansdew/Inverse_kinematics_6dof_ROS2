#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from robotic_arm_interfaces.msg import DhParameter

pi = 3.141592653589793

class dhParameter(Node):
    def __init__(self):
        super().__init__("dh_parameters")
        self.dh_params = [  [0.0     , 0.0   , 0.2  ],
                            [pi/2 , 0.0   , 0.   ],
                            [0.0     , 0.5   , 0.0   ],
                            [pi/2 , 0.0   , 0.5   ],
                            [-pi/2 , 0.0   , 0.0    ],
                            [pi/2  , 0.0   , 0.1  ]]
        self.alphai_1 = [row[0] for row in self.dh_params]
        self.ai_1 = [row[1] for row in self.dh_params]
        self.di = [row[2] for row in self.dh_params]
        
        self.dh_param_publisher = self.create_publisher(DhParameter, "dh_parameter",10)
        self.timer_ = self.create_timer(1.0, self.publish_dh_parameter)
        self.get_logger().info("DH_Parameter Publishing Started")
        
    def publish_dh_parameter(self):
        msg = DhParameter()
        msg.alpha = self.alphai_1
        msg.a = self.ai_1
        msg.d = self.di
        self.dh_param_publisher.publish(msg)
        
        
        
        
def main(args=None):
    rclpy.init(args=args)
    node=dhParameter()
    rclpy.spin(node)
    rclpy.shutdown()
    
if __name__ =="__main__":
    main()