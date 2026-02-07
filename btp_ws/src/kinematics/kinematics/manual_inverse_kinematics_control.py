#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import tkinter as tk

from robotic_arm_interfaces.msg import XyzRpy

pi = 3.141592653589793

class manual_target(Node):
    def __init__(self):
        super().__init__("manual_inverse_kinematics_control")
        
        self.root = tk.Tk()
        self.root.title("TARGET")  
          
        self.x = tk.Scale(self.root, from_=-0.9, to=0.9, resolution = 0.01, orient='horizontal', command=self.update_value, length = 200 , label="x") 
        self.x.set(0.5)
        self.x.pack()
        
        self.y = tk.Scale(self.root, from_=-0.9, to=0.9, resolution = 0.01, orient='horizontal', command=self.update_value, length = 200 , label="y")
        self.y.pack()
        
        self.z = tk.Scale(self.root, from_=-0.9, to=0.9, resolution = 0.01, orient='horizontal', command=self.update_value, length = 200 , label="z")
        self.z.set(-0.4)
        self.z.pack()
        
        self.r = tk.Scale(self.root, from_=-180, to=180, resolution = 1, orient='horizontal', command=self.update_value, length = 200 , label="roll")
        self.r.set(180)
        self.r.pack()
        
        self.p = tk.Scale(self.root, from_=-180, to=180, resolution = 1, orient='horizontal', command=self.update_value, length = 200 , label="pitch")
        self.p.pack()
        
        self.yaw = tk.Scale(self.root, from_=-180, to=180, resolution = 1, orient='horizontal', command=self.update_value, length = 200 , label="yaw")
        self.yaw.pack()
        
        self.target_publisher = self.create_publisher(XyzRpy,"target",10)
        self.root.mainloop()
    
    def update_value(self,value):
        msg = XyzRpy()
        msg.x = float(self.x.get())
        msg.y = float(self.y.get())
        msg.z = float(self.z.get())
        msg.r = float(self.r.get())
        msg.p = float(self.p.get())
        msg.yaw = float(self.yaw.get())
        self.target_publisher.publish(msg)
    

def main(args=None):
    rclpy.init(args=args)
    node=manual_target()
    rclpy.spin(node)
    rclpy.shutdown()
    

if __name__ =="__main__":
    main()