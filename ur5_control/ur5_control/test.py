#!/usr/bin/env python3

# -*- coding: utf-8 -*-

'''
*****************************************************************************************
*
*        		===============================================
*           		    Logistic coBot (LB) Theme (eYRC 2024-25)
*        		===============================================
*
*  This script should be used to implement Task 2A of Logistic coBot (LB) Theme (eYRC 2024-25).
*
*****************************************************************************************
'''

# Team ID:          [ LB_2693 ]
# Author List:		[ Ashutosh Singh ]
# Filename:		    task2a.py
# Functions:
#			        [ Comma separated list of functions in this file ]
# Nodes:		    Add your publishing and subscribing node
#			        Publishing Topics  - [ /tf ]
#                   Subscribing Topics - [ /camera/aligned_depth_to_color/image_raw, /etc... ]


################### IMPORT MODULES #######################
import rclpy
import sys
import time
from os import path

from pymoveit2 import MoveIt2
from rclpy.node import Node
from rclpy.duration import Duration
from threading import Thread
import tf2_ros
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf_transformations import euler_from_quaternion
from rclpy.callback_groups import ReentrantCallbackGroup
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

##################### CLASS DEFINITION #######################

class Servoing(Node):
    DEFAULT_MESH_CONFIGS = [
        {
            "filepath": "suzanne.stl",     # file name relative to the assets folder
            "position": [0.5, 0.0, 0.5],
            "quat_xyzw": [0.0, 0.0, -0.707, 0.707]
        },
        {
            "filepath": "box1.stl",
            "position": [0.2, 0.2, 0.3],
            "quat_xyzw": [0.0, 0.0, 0.0, 1.0]
        },
        {
            "filepath": "box2.stl",
            "position": [-0.3, -0.2, 0.4],
            "quat_xyzw": [0.0, 0.707, 0.0, 0.707]
        }
        # Add more entries as needed
    ]

    def __init__(self):
        '''
        Description:    Initialization of class aruco_tf
                        All classes have a function called __init__(), which is always executed when the class is being initiated.
                        The __init__() function is called automatically every time the class is being used to create a new object.
        '''

        super().__init__('Servoing_2A')                           # registering node
        self.get_logger().info('helo from Node :Servoing_2A')

        # Declare parameters for collision object handling
        self.declare_parameter("action", "add")
        for i, mesh_config in enumerate(self.DEFAULT_MESH_CONFIGS):
            self.declare_parameter(f"mesh_{i}_filepath", path.join(path.dirname(path.realpath(__file__)), "../../pymoveit2/examples/assets", mesh_config["filepath"]))
            self.declare_parameter(f"mesh_{i}_position", mesh_config["position"])
            self.declare_parameter(f"mesh_{i}_quat_xyzw", mesh_config["quat_xyzw"])

        ############ Topic PUBLISHER ############
        callback_group = ReentrantCallbackGroup()
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=ur5.joint_names(),
            base_link_name=ur5.base_link_name(),
            end_effector_name=ur5.end_effector_name(),
            group_name=ur5.MOVE_GROUP_ARM,
            callback_group=callback_group,
        )

        self.tf_buffer = tf2_ros.buffer.Buffer()                                        # buffer time used for listening transforms
        self.listener = tf2_ros.TransformListener(self.tf_buffer, self)

        qos_profile = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        self.twist_pub = self.create_publisher(
            TwistStamped,
            "/servo_node/delta_twist_cmds",
            qos_profile
        )

        ############ Topic SUBSCRIPTIONS ############



        
        ############ Constructor VARIABLES/OBJECTS ############
        processing_rate = 0.01
        self.all_ids_detect = False
        self.drop_position_found = False
        self.ids = []
        # self.handle_collision_object()                #   <------------------- to add collision object
        self.obj_list = [f"obj_{i}" for i in range(51)]
        self.transforms_dict = {} 
        self.drop_position = {}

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
        attach_request.model1_name= id
        attach_request.link1_name = 'link'
        attach_request.model2_name= 'ur5'
        attach_request.link2_name = 'wrist_3_link'
        self.attach_client.call_async(attach_request)
        

    def detachlink_service(self,id):
        
        detach_request=DetachLink.Request()
        detach_request.model1_name= id
        detach_request.link1_name = 'link'
        detach_request.model2_name= 'ur5'
        detach_request.link2_name = 'wrist_3_link'
        self.detach_client.call_async(detach_request)

    def remove_box(self,id):
        req = ServoLink.Request()
        req.box_name =  'box' + str(id) 
        req.box_link  = 'link'       
        self.servo_link.call_async(req)

    def handle_collision_object(self):
        action = self.get_parameter("action").get_parameter_value().string_value
        for i, mesh_config in enumerate(self.DEFAULT_MESH_CONFIGS):
            filepath = self.get_parameter(f"mesh_{i}_filepath").get_parameter_value().string_value
            position = self.get_parameter(f"mesh_{i}_position").get_parameter_value().double_array_value
            quat_xyzw = self.get_parameter(f"mesh_{i}_quat_xyzw").get_parameter_value().double_array_value
            mesh_id = f"mesh_{i}"

            # Check action and add/remove mesh
            if action == "add":
                self.get_logger().info(f"Adding collision mesh '{filepath}' at position {list(position)}")
                self.moveit2.add_collision_mesh(
                    filepath=filepath,
                    id=mesh_id,
                    position=position,
                    quat_xyzw=quat_xyzw,
                    frame_id=ur5.base_link_name(),
                )
            elif action == "remove":
                self.get_logger().info(f"Removing collision mesh with ID '{mesh_id}'")
                self.moveit2.remove_collision_mesh(id=mesh_id)


    def ur5_process(self):
        if not self.all_ids_detect:
            try:
                for id in self.obj_list:
                    try:
                        self.transform = self.tf_buffer.lookup_transform('base_link', id, rclpy.time.Time())
                        # print(self.transform)
                        if id not in self.ids:
                            self.ids.append(id)
                            self.transforms_dict[id] = {
                            'translation': [
                                self.transform.transform.translation.x,
                                self.transform.transform.translation.y,
                                self.transform.transform.translation.z
                            ],
                            'rotation': [
                                self.transform.transform.rotation.x,
                                self.transform.transform.rotation.y,
                                self.transform.transform.rotation.z,
                                self.transform.transform.rotation.w
                            ]
                        }
                        if len(self.ids) == 3:
                            self.all_ids_detect = True
                            break
                            

                    except TransformException as ex:
                        self.get_logger().info(f'Could not transform: {ex}')
            except Exception as e:
                raise e
            
        if self.all_ids_detect:    
            # print(self.ids)
            # print(self.transforms_dict)

            if not self.drop_position_found:
                drop_id = min(self.transforms_dict, key=lambda k: self.transforms_dict[k]['translation'][2])
                self.drop_position[drop_id] = self.transforms_dict[drop_id]
                del self.transforms_dict[drop_id]
                self.drop_position_found = True
    
            print(self.drop_position)

            




            # self.get_logger().info("Running ur5_process...")  # Replace print with ROS logger
            # __twist_msg = TwistStamped()
            # currentTime = self.get_clock().now().to_msg()
            # # __twist_msg.header.frame_id = ur5.base_link_name()
            # __twist_msg.header.frame_id ='base_link'
            # __twist_msg.header.stamp = currentTime
            # __twist_msg.twist.linear.x = 0.0
            # __twist_msg.twist.linear.y = 0.0
            # __twist_msg.twist.linear.z = 0.0
            # __twist_msg.twist.angular.x = 0.0
            # __twist_msg.twist.angular.y = 0.0
            # __twist_msg.twist.angular.z = 0.1
            
            # # Publishing twist message
            # self.twist_pub.publish(__twist_msg)

##################### FUNCTION DEFINITION #######################

def main():
    '''
    Description:    Main function which creates a ROS node and spin around for the aruco_tf class to perform it's task
    '''

    rclpy.init(args=sys.argv)                                       # initialisation

    arm_node = Servoing()                                   # creating a new object for class 'aruco_tf'

    rclpy.spin(arm_node)                                            # spining on the object to make it alive in ROS 2 DDS

    arm_node.destroy_node()                                         # destroy node after spin ends

    rclpy.shutdown()                                                # shutdown process

if __name__ == '__main__':
    '''
    Description:    If the python interpreter is running that module (the source file) as the main program, 
                    it sets the special __name__ variable to have a value “__main__”. 
                    If this file is being imported from another module, __name__ will be set to the module’s name.
                    You can find more on this here -> https://www.geeksforgeeks.org/what-does-the-if-__name__-__main__-do/
    '''

    main()