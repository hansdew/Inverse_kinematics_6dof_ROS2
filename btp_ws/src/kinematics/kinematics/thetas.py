#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import tkinter as tk

from robotic_arm_interfaces.msg import Thetas

pi = 3.141592653589793

class theta(Node):
    def __init__(self):
        super().__init__("thetas")
        
        self.root = tk.Tk()
        self.root.title("Slider Example")  
          
        self.theta1 = tk.Scale(self.root, from_=0, to=100, orient='horizontal', command=self.update_value)
        self.theta1.pack()
        
        self.theta2 = tk.Scale(self.root, from_=0, to=100, orient='horizontal', command=self.update_value)
        self.theta2.pack()
        
        self.theta3 = tk.Scale(self.root, from_=0, to=100, orient='horizontal', command=self.update_value)
        self.theta3.pack()
        
        self.theta4 = tk.Scale(self.root, from_=0, to=100, orient='horizontal', command=self.update_value)
        self.theta4.pack()
        
        self.theta5 = tk.Scale(self.root, from_=0, to=100, orient='horizontal', command=self.update_value)
        self.theta5.pack()
        
        self.theta6 = tk.Scale(self.root, from_=0, to=100, orient='horizontal', command=self.update_value)
        self.theta6.pack()
        
        self.thetas_publisher = self.create_publisher(Thetas,"thetas",10)
        self.root.mainloop()
    
    def update_value(self,value):
        msg = Thetas()
        msg.theta = [
            float(self.theta1.get()),
            float(self.theta2.get()),
            float(self.theta3.get()),
            float(self.theta4.get()),
            float(self.theta5.get()),
            float(self.theta6.get())
            ]
        self.thetas_publisher.publish(msg)
    

def main(args=None):
    rclpy.init(args=args)
    node=theta()
    rclpy.spin(node)
    rclpy.shutdown()
    

if __name__ =="__main__":
    main()