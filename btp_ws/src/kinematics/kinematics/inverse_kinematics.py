#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import sympy as sp
import numpy as np
from sympy import pi
import time

from robotic_arm_interfaces.msg import DhParameter, Thetas, XyzRpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Header
from builtin_interfaces.msg import Time, Duration

class inverse_kinematic(Node):
    def __init__(self):
        super().__init__("inverse_kinematics")
        
        self.thetas=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        self.dh_parameter_sub = self.create_subscription(DhParameter, "dh_parameter",self.dh_parameter_callback,10)
        self.thetas_pub = self.create_publisher(Thetas, "thetas",10)
        self.joint_state_pub = self.create_publisher(JointState, "joint_states",10)
        self.gazebo_joint_pose_trajectory_pub = self.create_publisher(JointTrajectory, "set_joint_trajectory",10)
        self.target_sub = self.create_subscription(XyzRpy, "target",self.target_callback,10)
        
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
        self.timer_ = self.create_timer(0.01, self.joint_state_pub_fun)
  
        
    def dh_parameter_callback(self,msg):
        self.dhparams=sp.Matrix(msg.alpha)
        self.dhparams=sp.Matrix.hstack(self.dhparams,sp.Matrix(msg.a))
        self.dhparams=sp.Matrix.hstack(self.dhparams,sp.Matrix(msg.d))
        self.d1 = self.dhparams[0,2]
        self.a2 = self.dhparams[2,1]
        self.d4 = self.dhparams[3,2]
        self.d6 = self.dhparams[5,2]
        
    def target_callback(self,msg):
        x = msg.x
        y = msg.y
        z = msg.z
        r = msg.r
        p = msg.p
        yaw = msg.yaw
        r = r*pi/180
        p = p*pi/180
        yaw = yaw*pi/180
        target  = sp.Matrix([[1,0,0,x],
                            [0,sp.cos(r),-sp.sin(r),y],
                            [0,sp.sin(r),sp.cos(r),z],
                            [0,0,0,1]]) \
                    *sp.Matrix([[sp.cos(p),0,sp.sin(p),0],
                            [0,1,0,0],
                            [-sp.sin(p),0,sp.cos(p),0],
                            [0,0,0,1]])\
                    *sp.Matrix([[sp.cos(yaw),-sp.sin(yaw),0,0],
                            [sp.sin(yaw),sp.cos(yaw),0,0],
                            [0,0,1,0],
                            [0,0,0,1]])
        self.inverse_kinematics(target)
                    
    def inverse_kinematics(self,target):
        i_matrix=sp.Matrix([[1,0,0,0],
                           [0,1,0,0],
                           [0,0,1,0],
                           [0,0,0,1]])
        end_transformation = sp.Matrix([[1,0,0,0],
                                    [0,1,0,0],
                                    [0,0,1,self.d6],
                                    [0,0,0,1]])
        target = target * end_transformation.inv()
        x=float(target[0,3])
        y=float(target[1,3])
        z=float(target[2,3]-self.d1)
        
        s3 = float((x*x+y*y+z*z-self.a2*self.a2-self.d4*self.d4)/(2*self.a2*self.d4))
        c3 = float(np.sqrt(1-s3*s3))
        
        t1 = np.arctan2(y,x)
        t3 = np.arctan2(s3,c3)
        
        k2 = float(self.a2+self.d4*np.sin(t3))
        k1 = float(-self.d4*np.cos(t3))
        
        t2 = np.arctan2(k2,k1)-np.arctan2(np.sqrt(k1*k1+k2*k2-z*z),z)
        
        transformed_matrix=i_matrix
        # transformed_matrix_substituded_list = [transformed_matrix]
        for i in range(1,4):
            transformed_matrix=transformed_matrix*self.trans_matrix.subs({ self.alpha_i_1:self.dhparams[i-1,0],\
                                                        self.a_i_1:self.dhparams[i-1,1],\
                                                        self.d_i:self.dhparams[i-1,2],\
                                                        self.theta_i:self.theta[i]})
            transformed_matrix_substituded = transformed_matrix.subs({ self.theta[1]:t1, \
                                            self.theta[2]:t2, \
                                            self.theta[3]:t3, })
            # transformed_matrix_substituded_list.append(transformed_matrix_substituded.evalf(3))
            
        # rot03 = transformed_matrix_substituded_list[3]
        rot03 = transformed_matrix_substituded
        target = rot03.inv() * target
        
        r11 = float(target[1,1])
        r10 = float(target[1,0])
        r12 = float(target[1,2])
        r02 = float(target[0,2])
        r22 = float(target[2,2])
        
        t4 = np.arctan2(r22,r02)
        t6 = np.arctan2(-r11,r10)
        t5 = np.arctan2(r02/np.cos(t4),-r12)
        
        # for i in range(4,7):
        #     transformed_matrix=transformed_matrix*self.trans_matrix.subs({ self.alpha_i_1:self.dhparams[i-1,0],\
        #                                                 self.a_i_1:self.dhparams[i-1,1],\
        #                                                 self.d_i:self.dhparams[i-1,2],\
        #                                                 self.theta_i:self.theta[i]})
        #     transformed_matrix_substituded = transformed_matrix.subs({ self.theta[1]:t1, \
        #                                     self.theta[2]:t2, \
        #                                     self.theta[3]:t3, \
        #                                     self.theta[4]:t4, \
        #                                     self.theta[5]:t5, \
        #                                     self.theta[6]:t6})
        #     transformed_matrix_substituded_list.append(transformed_matrix_substituded.evalf(3))
        
        self.thetas = [t1,t2,t3,t4,t5,t6]
        for i in self.thetas:
            if i==None:
                i=0.0
        
        self.pub()
        self.joint_state_pub_fun()
        
        self.get_logger().info(f" {t1:.2f} , {t2:.2f} , {t3:.2f} , {t4:.2f} , {t5:.2f} , {t6:.2f} ")
        # thetas = sp.Matrix(self.thetas)*180/pi
        # sp.pprint(thetas.evalf(3))
        
        
        # sp.pprint(transformed_matrix_substituded_list)
        

    def pub(self):
        thetas=Thetas()
        thetas.theta=self.thetas
        self.thetas_pub.publish(thetas)
        
    def joint_state_pub_fun(self):
        joint_states = JointState()

        # Get the current time using ROS 2 clock
        now = self.get_clock().now()

        # Set the time in seconds and nanoseconds
        joint_states.header.stamp = now.to_msg()  # Automatically sets sec and nanosec

        # Joint names and positions
        joint_states.name = ["base_link1_joint",
                             "link1_link2",
                             "link2_link3",
                             "link3_link4",
                             "link4_link5",
                             "link5_link6"]
                             
        joint_states.position = self.thetas

        # Publish joint states
        self.joint_state_pub.publish(joint_states)
        
        
        
        # joint_trajectory = JointTrajectory()
        # # joint_trajectory.header.stamp=joint_states.header.stamp
        # joint_trajectory.header.frame_id="base_foot_print"
        
        # joint_trajectory.joint_names=joint_states.name
        
        # point = JointTrajectoryPoint()
        # point.positions = [round(x,2) for x in self.thetas]
        # # point.velocities = [0.01] * 6
        # # point.accelerations = [0.0] * 6
        # point.effort = [1000.0] * 6
        # point.time_from_start.sec = 2

        # joint_trajectory.points.append(point)
        # joint_trajectory.points.append(point)
        
        
        # self.use_sim_time = True
        
        # self.gazebo_joint_pose_trajectory_pub.publish(joint_trajectory)


        
    
def main(args=None):
    rclpy.init(args=args)
    node = inverse_kinematic()
    rclpy.spin(node)
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()


        
    