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
    def __init__(self):
        '''
        Description:    Initialization of class aruco_tf
                        All classes have a function called __init__(), which is always executed when the class is being initiated.
                        The __init__() function is called automatically every time the class is being used to create a new object.
        '''

        super().__init__('Servoing_2A')                           # registering node
        self.get_logger().info('helo from Node :Servoing_2A')

        ############ Topic PUBLISHER ############
        callback_group = ReentrantCallbackGroup()
        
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
        self.obj_list = [f"obj_{i}" for i in range(51)]
        self.transforms_dict = {} 
        self.drop_position = {}
        self.eef_Transform = []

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
                            ],
                            'relative_position': None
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

                object_ids = list(self.transforms_dict.keys())
                if len(object_ids) == 2:
                    id_1, id_2 = object_ids[0], object_ids[1]
                    y_1 = self.transforms_dict[id_1]['translation'][1]
                    y_2 = self.transforms_dict[id_2]['translation'][1]
                    
                    if y_1 > y_2:
                        self.transforms_dict[id_1]['relative_position'] = 'left'
                        self.transforms_dict[id_2]['relative_position'] = 'right'
                    else:
                        self.transforms_dict[id_1]['relative_position'] = 'right'
                        self.transforms_dict[id_2]['relative_position'] = 'left'
    
            # print(self.drop_position)
            # print(self.transforms_dict)

            try:
                self.eef_Transform = self.tf_buffer.lookup_transform('base_link', 'tool0', rclpy.time.Time())
                # print(self.eef_Transform)
                self.pick_and_drop()
                

            except TransformException as ex:
                self.get_logger().info(f'Could not transform: {ex}')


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