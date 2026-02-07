#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import sympy as sp
from sympy import pi

from robotic_arm_interfaces.msg import DhParameter, Thetas

class forward_kinematic(Node):
    def __init__(self):
        super().__init__("forward_kinematics")
        
        self.dh_parameter_sub = self.create_subscription(DhParameter, "dh_parameter",self.dh_parameter_callback,10)
        self.thetas_sub = self.create_subscription(Thetas, "thetas",self.thetas_callback,10)
        
        self.alpha_i_1 , self.a_i_1, self.d_i, self.theta_i = sp.symbols('alpha_i_1 a_i_1 d_i theta_i')
        self.theta = sp.symbols('theta0 theta1 theta2 theta3 theta4 theta5 theta6 theta7')
        
        self.trans_matrix  = sp.Matrix([[1,0,0,0],
                                [0,sp.cos(self.alpha_i_1),-sp.sin(self.alpha_i_1),0],
                                [0,sp.sin(self.alpha_i_1),sp.cos(self.alpha_i_1),0],
                                [0,0,0,1]]) \
                        *sp.Matrix([[1,0,0,self.a_i_1],
                                [0,1,0,0],
                                [0,0,1,0],
                                [0,0,0,1]])\
                        *sp.Matrix([[sp.cos(self.theta_i),-sp.sin(self.theta_i),0,0],
                                [sp.sin(self.theta_i),sp.cos(self.theta_i),0,0],
                                [0,0,1,0],
                                [0,0,0,1]])\
                        *sp.Matrix([[1,0,0,0],
                                [0,1,0,0],
                                [0,0,1,self.d_i],
                                [0,0,0,1]])
    def dh_parameter_callback(self,msg):
        self.dhparams=sp.Matrix(msg.alpha)
        self.dhparams=sp.Matrix.hstack(self.dhparams,sp.Matrix(msg.a))
        self.dhparams=sp.Matrix.hstack(self.dhparams,sp.Matrix(msg.d))
        
    def thetas_callback(self,msg):
        self.thetas=sp.Matrix(msg.theta)
        sp.pprint(self.dhparams.shape)
        self.forward_kinematics_computation()
        
    def forward_kinematics_computation(self):
        i_matrix=sp.Matrix([[1,0,0,0],
                           [0,1,0,0],
                           [0,0,1,0],
                           [0,0,0,1]])
        transformed_matrix=i_matrix
        transformed_matrix_substituded_list = [i_matrix]
        for i in range(1,7):
            transformed_matrix=transformed_matrix * self.trans_matrix.subs({ self.alpha_i_1:self.dhparams[i-1,0],\
                                                        self.a_i_1:self.dhparams[i-1,1],\
                                                        self.d_i:self.dhparams[i-1,2],\
                                                        self.theta_i:self.theta[i]})
            transformed_matrix_substituded = transformed_matrix.subs({ self.theta[1]:self.thetas[0]*pi/180, \
                                            self.theta[2]:self.thetas[1]*pi/180, \
                                            self.theta[3]:self.thetas[2]*pi/180, \
                                            self.theta[4]:self.thetas[3]*pi/180, \
                                            self.theta[5]:self.thetas[4]*pi/180, \
                                            self.theta[6]:self.thetas[5]*pi/180})
            transformed_matrix_substituded_list.append(transformed_matrix_substituded.evalf(3))
        
        sp.pprint(transformed_matrix_substituded_list[6])

def main(args=None):
    rclpy.init(args=args)
    node = forward_kinematic()
    rclpy.spin(node)
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()