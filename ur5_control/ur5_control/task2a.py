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
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from tf2_ros.transform_listener import TransformListener
from control_msgs.msg import JointJog
from std_msgs.msg import Header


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
        self.joint_pub = self.create_publisher(JointJog, '/servo_node/delta_joint_cmds', 10)

        ############ Topic SUBSCRIPTIONS ############



        
        ############ Constructor VARIABLES/OBJECTS ############
        processing_rate = 0.01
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
        self.joint_names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint']
        self.velocities = [0.0, 0.0, 0.0]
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

        # # msg = JointJog()
        # # msg.header = Header()
        # # msg.header.stamp = self.get_clock().now().to_msg()
        # # msg.joint_names = self.joint_names
        # # msg.velocities = self.velocities
        # # msg.duration = 0.1

        # # # Publish the message
        # # self.publisher.publish(msg)

    def go_to_position(self, target, rotational, relative_position, state):
        
        if self.y_done == False:
            self.y_rotation(state= False, target=target)

        self.position_reached = state
        result = False
        __twist_msg = TwistStamped()
        tolerance = 0.1
        kp = 10.0  # Proportional gain for movement
        kp_= 5.0
        max_velocity = 10.0

        while not self.position_reached:
            try:
                # Fetch the current transform for the end-effector
                self.eef_Transform = self.tf_buffer.lookup_transform(
                    'base_link', 'tool0', rclpy.time.Time(), timeout=Duration(seconds=1.0)
                )

                # Current EEF position
                current_translation = [
                    self.eef_Transform.transform.translation.x,
                    self.eef_Transform.transform.translation.y,
                    self.eef_Transform.transform.translation.z,
                ]

                # Compute errors in X, Y, Z
                error_x = target[0] - current_translation[0]
                error_y = target[1] - current_translation[1]
                error_z = target[2] - current_translation[2]

                # Break loop if errors are within tolerance
                if (
                    abs(error_x) <= tolerance
                    and abs(error_y) <= tolerance
                    and abs(error_z) <= tolerance
                ):
                    __twist_msg.twist.linear.x = 0.0
                    __twist_msg.twist.linear.y = 0.0
                    __twist_msg.twist.linear.z = 0.0
                    self.twist_pub.publish(__twist_msg)
                    self.get_logger().info("EEF reached target box position.")
                    self.position_reached = True
                    result = True

                # Compute velocities using proportional control
                vel_x = max(min(kp * error_x, max_velocity), -max_velocity)
                vel_y = max(min(kp * error_y, max_velocity), -max_velocity)
                vel_z = max(min(kp_ * error_z, max_velocity), -max_velocity)

                # Create and publish the twist message
                __twist_msg.header.stamp = self.get_clock().now().to_msg()
                __twist_msg.header.frame_id = 'base_link'
                __twist_msg.twist.linear.x = vel_x
                __twist_msg.twist.linear.y = vel_y
                __twist_msg.twist.linear.z = vel_z
                __twist_msg.twist.angular.x = 0.0
                __twist_msg.twist.angular.y = 0.0
                __twist_msg.twist.angular.z = 0.0

                self.twist_pub.publish(__twist_msg)

            except TransformException as ex:
                self.get_logger().error(f"Transform exception: {ex}")
                break

            # Allow the executor to process other callbacks
            rclpy.spin_once(self, timeout_sec=0.0001)
        return result

    def y_rotation(self,state, target):
        tolerance = 0.1
        kp_y = 10.0  # Proportional gain
        self.y_rotated = state
        while not self.y_rotated:
            try:
                # Get the transform
                self.eef_Transform = self.tf_buffer.lookup_transform(
                    'base_link', 'tool0', rclpy.time.Time(), timeout=Duration(seconds=1.0)
                )
                translation = [self.eef_Transform.transform.translation.x, self.eef_Transform.transform.translation.y, self.eef_Transform.transform.translation.z]
                quaternion = [
                    self.eef_Transform.transform.rotation.x,
                    self.eef_Transform.transform.rotation.y,
                    self.eef_Transform.transform.rotation.z,
                    self.eef_Transform.transform.rotation.w,
                ]
                _, _, current_yaw = euler_from_quaternion(quaternion)
                # print(current_yaw)
                #Calculate yaw error and velocity
                # y_error = 3.14 - current_yaw
                if target[1] >= translation[1]: 
                    y_error = 3.14 - current_yaw
                if target[1] <= translation[1]:
                    y_error = 0.01 - current_yaw

                if abs(y_error) <= tolerance:
                    self.y_rotated = True
                    self.get_logger().info("Y rotation complete.")
                    self.y_done = True
                    break

                y_velocity = kp_y * y_error
                # y_velocity = max(min(y_velocity, 0.5), -0.5)

                # Publish command
                msg = JointJog()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.joint_names = self.joint_names
                msg.velocities = [y_velocity, 0.0, 0.0]
                msg.duration = 0.1
                self.joint_pub.publish(msg)

            except TransformException as ex:
                self.get_logger().error(f"Error in go_to_position: {ex}")

            # Allow the executor to process other callbacks
            rclpy.spin_once(self, timeout_sec=0.0001)


    def move_up(self, state):
        __twist_msg = TwistStamped()
        tolerance = 0.1
        self.turned_up = state
        kp = 10.0  # Proportional gain
        while not self.turned_up:
            try:
                # Fetch the current transform for the end-effector's orientation
                self.eef_Transform = self.tf_buffer.lookup_transform(
                    'base_link', 'tool0', rclpy.time.Time(), timeout=Duration(seconds=1.0)
                )
                translation = [
                    self.eef_Transform.transform.translation.x,
                    self.eef_Transform.transform.translation.y,
                    self.eef_Transform.transform.translation.z,
                ]
                # Convert quaternion to roll, pitch, yaw

                # Calculate the error in the roll direction (we want it to be -pi)
                # turn_down_error = 3.14 - current_roll
                turn_down_error = 0.6 - translation[2]
                # print(turn_down_error)
                kp = 5.0  # Proportional gain
                turn_up_vel = kp * turn_down_error
                if abs(turn_down_error) <= tolerance:
                    __twist_msg.twist.linear.y = 0.0
                    __twist_msg.twist.linear.x = 0.0
                    __twist_msg.twist.linear.z = 0.0
                    __twist_msg.twist.angular.x = 0.0
                    __twist_msg.twist.angular.y = 0.0
                    __twist_msg.twist.angular.z = 0.0
                    self.twist_pub.publish(__twist_msg)
                    self.get_logger().info("Reached target position.")
                    self.turned_up = True
                    return

                # turn_up_vel = max(min(turn_up_vel, 0.5), -0.5)
                # Create and publish the twist message
                __twist_msg.header.stamp = self.get_clock().now().to_msg()
                __twist_msg.header.frame_id = 'base_link'
                __twist_msg.twist.linear.y = 0.0
                __twist_msg.twist.linear.x = 0.0
                __twist_msg.twist.linear.z = turn_up_vel
                __twist_msg.twist.angular.x = 0.0
                __twist_msg.twist.angular.y = 0.0
                __twist_msg.twist.angular.z = 0.0

                self.twist_pub.publish(__twist_msg)

            except TransformException as ex:
                self.get_logger().error(f"Error during rotation: {ex}")

            # Allow the executor to process other callbacks to keep the system responsive
            rclpy.spin_once(self, timeout_sec=0.0001)

    def rotate_eef_down(self):
        __twist_msg = TwistStamped()
        tolerance = 0.01
        kp = 10.0  # Proportional gain
        while not self.eef_face_down:
            try:
                # Fetch the current transform for the end-effector's orientation
                self.eef_Transform = self.tf_buffer.lookup_transform(
                    'base_link', 'tool0', rclpy.time.Time(), timeout=Duration(seconds=1.0)
                )
                quaternion = [
                    self.eef_Transform.transform.rotation.x,
                    self.eef_Transform.transform.rotation.y,
                    self.eef_Transform.transform.rotation.z,
                    self.eef_Transform.transform.rotation.w,
                ]
                # Convert quaternion to roll, pitch, yaw
                current_pitch, current_roll, _ = euler_from_quaternion(quaternion)

                # Calculate the error in the roll direction (we want it to be -pi)
                # turn_down_error = 3.14 - current_roll
                turn_down_error = 3.14 - current_pitch
                print(turn_down_error)
                # kp = 10.0  # Proportional gain
                turn_down_vel = kp * turn_down_error
                if abs(turn_down_error) <= tolerance:
                    __twist_msg.twist.linear.y = 0.0
                    __twist_msg.twist.linear.x = 0.0
                    __twist_msg.twist.linear.z = 0.0
                    __twist_msg.twist.angular.x = 0.0
                    __twist_msg.twist.angular.y = 0.0
                    __twist_msg.twist.angular.z = 0.0
                    self.twist_pub.publish(__twist_msg)
                    self.get_logger().info("Reached target position.")
                    self.eef_face_down = True
                    return

                # turn_down_vel = max(min(turn_down_vel, 0.5), -0.5)
                # Create and publish the twist message
                __twist_msg.header.stamp = self.get_clock().now().to_msg()
                __twist_msg.header.frame_id = 'base_link'
                __twist_msg.twist.linear.y = 0.0
                __twist_msg.twist.linear.x = 0.0
                __twist_msg.twist.linear.z = 0.0
                __twist_msg.twist.angular.x = 0.0
                __twist_msg.twist.angular.y = turn_down_vel
                __twist_msg.twist.angular.z = 0.0

                self.twist_pub.publish(__twist_msg)

            except TransformException as ex:
                self.get_logger().error(f"Error during rotation: {ex}")

            # Allow the executor to process other callbacks to keep the system responsive
            rclpy.spin_once(self, timeout_sec=0.0001)


    def go_to_drop(self,Target, state = None):
        result = False
        __twist_msg = TwistStamped()
        tolerance = 0.1
        kp_drop = 20.0  # Proportional gain
        max_velocity = 10.0
        kp_drop_ = 10.0
        if state == False:
            self.y_rotated_toward_drop = False
            self.drop_position_reached = False

        # while not self.y_rotated_toward_drop: 
        #     try:
        #         # Get the transform
        #         self.eef_Transform = self.tf_buffer.lookup_transform(
        #             'base_link', 'tool0', rclpy.time.Time(), timeout=Duration(seconds=1.0)
        #         )
        #         translation = [self.eef_Transform.transform.translation.x, self.eef_Transform.transform.translation.y, self.eef_Transform.transform.translation.z]
        #         quaternion = [
        #             self.eef_Transform.transform.rotation.x,
        #             self.eef_Transform.transform.rotation.y,
        #             self.eef_Transform.transform.rotation.z,
        #             self.eef_Transform.transform.rotation.w,
        #         ]
        #         _, _, current_yaw = euler_from_quaternion(quaternion)
        #         # print(current_yaw)
        #         #Calculate yaw error and velocity
                
        #         y_error = 1.57 - current_yaw
            
        #         if abs(y_error) <= tolerance:
        #             self.y_rotated = True
        #             self.get_logger().info("Y rotation complete.")
        #             break

        #         y_velocity = kp_drop * y_error
        #         y_velocity = max(min(y_velocity, 0.5), -0.5)

        #         # Publish command
        #         msg = JointJog()
        #         msg.header.stamp = self.get_clock().now().to_msg()
        #         msg.joint_names = self.joint_names
        #         msg.velocities = [y_velocity, 0.0, 0.0]
        #         msg.duration = 0.1
        #         self.joint_pub.publish(msg)

        #     except TransformException as ex:
        #         self.get_logger().error(f"Error in go_to_position: {ex}")

        #     # Allow the executor to process other callbacks
        #     rclpy.spin_once(self, timeout_sec=0.0001)

        while not self.drop_position_reached:
            try:
                # Fetch the current transform for the end-effector
                self.eef_Transform = self.tf_buffer.lookup_transform(
                    'base_link', 'tool0', rclpy.time.Time(), timeout=Duration(seconds=1.0)
                )

                # Current EEF position
                current_translation = [
                    self.eef_Transform.transform.translation.x,
                    self.eef_Transform.transform.translation.y,
                    self.eef_Transform.transform.translation.z,
                ]

                # Compute errors in X, Y, Z
                error_x = Target[0] - current_translation[0]
                error_y = Target[1] - current_translation[1]
                error_z = Target[2] - current_translation[2]

                # Break loop if errors are within tolerance
                if (
                    abs(error_x) <= tolerance
                    and abs(error_y) <= tolerance
                    and abs(error_z) <= tolerance
                ):
                    __twist_msg.twist.linear.x = 0.0
                    __twist_msg.twist.linear.y = 0.0
                    __twist_msg.twist.linear.z = 0.0
                    self.twist_pub.publish(__twist_msg)
                    self.get_logger().info("EEF reached target box position.")
                    self.drop_position_reached = True
                    result = True

                # Compute velocities using proportional controlself.number
                vel_x = max(min(kp_drop * error_x, max_velocity), -max_velocity)
                vel_y = max(min(kp_drop * error_y, max_velocity), -max_velocity)
                vel_z = max(min(kp_drop_ * error_z, max_velocity), -max_velocity)

                # Create and publish the twist message
                __twist_msg.header.stamp = self.get_clock().now().to_msg()
                __twist_msg.header.frame_id = 'base_link'
                __twist_msg.twist.linear.x = vel_x
                __twist_msg.twist.linear.y = vel_y
                __twist_msg.twist.linear.z = vel_z
                __twist_msg.twist.angular.x = 0.0
                __twist_msg.twist.angular.y = 0.0
                __twist_msg.twist.angular.z = 0.0

                self.twist_pub.publish(__twist_msg)

            except TransformException as ex:
                self.get_logger().error(f"Transform exception: {ex}")
                break

            # Allow the executor to process other callbacks
            rclpy.spin_once(self, timeout_sec=0.0001)
        return result

    

    def ur5_process(self):
        print("lolololo")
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
                        if len(self.ids) == self.number:
                            self.all_ids_detect = True
                            self.ids.clear()
                            break
                            

                    except TransformException as ex:
                        self.get_logger().info(f'Could not transform: {ex}')

            except Exception as e:
                raise e
            
        if self.all_ids_detect:    
            # print(self.ids)
            # print(self.transforms_dict)

            if not self.drop_position_found:
                self.drop_id = min(self.transforms_dict, key=lambda k: self.transforms_dict[k]['translation'][2])
                self.drop_position[self.drop_id] = self.transforms_dict[self.drop_id]
                self.drop_position[self.drop_id]['relative_position'] = 'default'
                # self.drop_position[self.drop_id]['translation'][2] = self.drop_position[self.drop_id]['translation'][2] - 2.5
                self.drop_position[self.drop_id]['translation'][2] = -0.1
                del self.transforms_dict[self.drop_id]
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
                
                if self.eef_face_down == False:
                    self.rotate_eef_down()
                    self.move_up(state=False)
                i = 0
                for id in self.transforms_dict:
                    print(id)
                    print(self.transforms_dict[id]['relative_position'])
                    # self.y_rotation(state= False, target=self.transforms_dict[id]['translation'])
                    result_reached = self.go_to_position(self.transforms_dict[id]['translation'],self.transforms_dict[id]['rotation'],self.transforms_dict[id]['relative_position'], state = False)
                    if result_reached == True:
                        self.attachlink_service(int(id[4:]))
                        self.move_up(state=False)
                    drop_result_reached = self.go_to_drop(self.drop_position[self.drop_id]['translation'], state= False)
                    if drop_result_reached ==True:
                        self.detachlink_service(int(id[4:]))
                        self.remove_box(int(id[4:]))
                        self.move_up(state=False)
                exit(0)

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
    '''

    main()