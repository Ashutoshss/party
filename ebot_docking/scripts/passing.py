#!/usr/bin/env python3

'''
*****************************************************************************************
*
*        		===============================================
*           		    Logistic coBot (LB) Theme (eYRC 2024-25)
*        		===============================================
*
*  This script should be used to implement Task 3B of Logistic coBot (LB) Theme (eYRC 2024-25).
*
*****************************************************************************************
'''

# Team ID:          [ LB_2693 ]
# Author List:		[ Ashutosh Singh ,Ritwik Shankar ,Pranit Somkuwar ]
# Filename:		    passing.py
# Functions:
#			        [ Comma separated list of functions in this file ]
# Nodes:		    Add your publishing and subscribing node
#			        Publishing Topics  - []
#                   Subscribing Topics - []


################### IMPORT MODULES #######################
import rclpy
import sys
import time
from os import path

from rclpy.node import Node
from rclpy.duration import Duration
from threading import Thread
import tf2_ros
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from tf2_ros.transform_listener import TransformListener
from control_msgs.msg import JointJog
from std_msgs.msg import Header


from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import TwistStamped
from pymoveit2.robots import ur5
from builtin_interfaces.msg import Time
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

from copy import deepcopy
import math, time
from math import cos, sin

from servo_msgs.srv import ServoLink
from linkattacher_msgs.srv import AttachLink,DetachLink
from std_srvs.srv import Trigger
from ebot_docking.srv import MoveArm

class ArmController(Node):
    def __init__(self):
        super().__init__('Servoing_3B')                           # registering node
        self.get_logger().info('helo from Node :Servoing_3B')
    
        self.callback_group = ReentrantCallbackGroup()
        
        self.tf_buffer = tf2_ros.buffer.Buffer()                                        # buffer time used for listening transforms
        self.listener = tf2_ros.TransformListener(self.tf_buffer, self)

        qos_profile = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        ############ Topic PUBLISHER ############

        self.twist_pub = self.create_publisher(
            TwistStamped,
            "/servo_node/delta_twist_cmds",
            qos_profile
        )
        self.joint_pub = self.create_publisher(JointJog, '/servo_node/delta_joint_cmds', 10)

        # Create a ROS2 service for controlling docking behavior, can add another custom service message
        self.arm_control_srv = self.create_service(MoveArm, 'arm_control', self.Arm_control_callback, callback_group=self.callback_group)


        ############ Constructor VARIABLES/OBJECTS ############
        processing_rate = 0.01
        self.box_loaded = False
        self.pick_drop = False
        self.joint_names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint']
        self.velocities = [0.0, 0.0, 0.0]

        self.all_ids_detect = False
        self.drop_position_found = False
        self.ids = []
        self.obj_list = [f"obj_{i}" for i in range(21)]
        self.drop_id = None
        self.transforms_dict = {} 
        self.drop_position = {}
        self.eef_Transform = []
        self.eef_translation =[0.0, 0.0, 0.0]
        self.eef_rotational = [0.0, 0.0, 0.0]
        
        self.eef_face_down = False
        self.y_rotated = False
        self.pick_box = False
        self.turned_up = False
        self.position_reached = False
        self.y_rotated_toward_drop = False
        self.after_drop_turned_up = False
        self.y_done = False
        self.more_id_detected = False
        self.number= 3

        self.start_servo_client = self.create_client(Trigger, '/servo_node/start_servo')

        while not self.start_servo_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /servo_node/start_servo service...')
        self.start_servo()

        self.servo_link = self.create_client(ServoLink, '/SERVOLINK')
        while not self.servo_link.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Servo service not available, waiting again...')

        self.attach_client =self.create_client(AttachLink, '/GripperMagnetON')
        while not self.attach_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('EEF attach service not available, waiting again...')

        self.detach_client =self.create_client(DetachLink, '/GripperMagnetOFF')
        while not self.detach_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('EEF detach service not available, waiting again...')

        self.timer = self.create_timer(processing_rate,self.ur5_process)

    def start_servo(self):
        # Call the start_servo service to initiate MoveIt Servo
        request = Trigger.Request()
        future = self.start_servo_client.call_async(request)
        future.add_done_callback(self.start_servo_callback)

    def start_servo_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info('MoveIt Servo started successfully.')
            else:
                self.get_logger().error('Failed to start MoveIt Servo: ' + response.message)
        except Exception as e:
            self.get_logger().error('Service call failed: %r' % (e,))

    def attachlink_service(self,id):
        print(id)
        
        attach_request=AttachLink.Request()
        attach_request.model1_name= 'box' + str(id) 
        attach_request.link1_name = 'link'
        attach_request.model2_name= 'ur5'
        attach_request.link2_name = 'wrist_3_link'
        self.attach_client.call_async(attach_request)
        

    def detachlink_service(self,id):
        
        detach_request=DetachLink.Request()
        detach_request.model1_name= 'box' + str(id) 
        detach_request.link1_name = 'link'
        detach_request.model2_name= 'ur5'
        detach_request.link2_name = 'wrist_3_link'
        self.detach_client.call_async(detach_request)

    def remove_box(self,id):
        req = ServoLink.Request()
        req.box_name =  'box' + str(id) 
        req.box_link  = 'link'       
        self.servo_link.call_async(req)

    def ur5_process(self):
        # print("lol from ur5_process")
        if self.pick_drop:
            print("hello>>>>>>>>>>>")
            self.box_loaded = True

    def Arm_control_callback(self, request, response):
        # Extract desired docking parameters from the service request
        #
        #
        self.box_loaded = False
        # Reset flags and start the docking process
        #
        #

        # Log a message indicating that service has started
        self.get_logger().info("Servoing started!")

        # Create a rate object to control the loop frequency
        rate = self.create_rate(2, self.get_clock())

        # Wait until the robot is picking and droping
        while not self.box_loaded:
            self.get_logger().info("Waiting for the drop...")
            self.pick_drop = True
            rate.sleep()

        # Set the service response indicating success
        self.get_logger().info("droped the box...")         #sufweh idhar id bhi print kar na hai
        response.success = True
        response.message = "Arm control initiated"
        return response
    
def main(args=None):
    rclpy.init(args=args)

    my_robot_docking_controller = ArmController()

    executor = MultiThreadedExecutor()
    executor.add_node(my_robot_docking_controller)

    executor.spin()

    my_robot_docking_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()