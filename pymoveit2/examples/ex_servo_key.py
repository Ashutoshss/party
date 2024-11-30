#!/usr/bin/env python3

# -*- coding: utf-8 -*-

################### IMPORT MODULES #######################
import rclpy
import sys
import time
from os import path

from rclpy.node import Node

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
import keyboard
from std_srvs.srv import Trigger

##################### CLASS DEFINITION #######################

class Servoing(Node):
    def __init__(self):
        '''
        Description:    Initialization of class aruco_tf
                        All classes have a function called __init__(), which is always executed when the class is being initiated.
                        The __init__() function is called automatically every time the class is being used to create a new object.
        '''

        super().__init__('Servoing')                           # registering node
        self.get_logger().info('helo from Node :Servoing')
        print(
            """
            This node takes keypresses from the keyboard and publishes them
            as Twist/TwistStamped messages. It works best with a US keyboard layout.
            ---------------------------
            Moving around:
                 w     
            a    s    d
                 x     

            t : up (+z)
            b : down (-z)

            turn around:
                 i     
            j    s    l
                 k     

            anything else : stop

            q/e : increase/decrease max speeds by 10%
            

            CTRL-C to quit
                    """
                )

        ############ Topic PUBLISHER ############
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
        
        ############ Constructor VARIABLES/OBJECTS ############
        processing_rate = 0.01
        self.speed = 2.0
        self.start_servo_client = self.create_client(Trigger, '/servo_node/start_servo')
        while not self.start_servo_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /servo_node/start_servo service...')
        self.start_servo()
        
        self.timer = self.create_timer(processing_rate,self.servo_cmd)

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

    def move_servo(self,x,y,z,x_,y_,z_,speed):

        self.get_logger().info("Running ur5_process...")  # Replace print with ROS logger
        __twist_msg = TwistStamped()
        currentTime = self.get_clock().now().to_msg()
        # __twist_msg.header.frame_id = ur5.base_link_name()
        __twist_msg.header.frame_id ='base_link'
        __twist_msg.header.stamp = currentTime
        __twist_msg.twist.linear.x = x*speed
        __twist_msg.twist.linear.y = y*speed
        __twist_msg.twist.linear.z = z*speed
        __twist_msg.twist.angular.x = x_*speed
        __twist_msg.twist.angular.y = y_*speed
        __twist_msg.twist.angular.z = z_*speed
        
        # Publishing twist message
        self.twist_pub.publish(__twist_msg)
    
    def servo_cmd(self):
        x, y, z = 0.0, 0.0, 0.0        # Linear velocities
        x_, y_, z_ = 0.0, 0.0, 0.0     # Angular velocities
        speed = self.speed             # Current speed

        if keyboard.is_pressed('q'):
            self.speed = min(self.speed + 0.1, 5.0)  # Cap at 5.0
            self.get_logger().info(f"Speed increased to {self.speed:.1f}")
        if keyboard.is_pressed('e'):
            self.speed = max(self.speed - 0.1, 0.1)  # Minimum 0.1
            self.get_logger().info(f"Speed decreased to {self.speed:.1f}")

        if keyboard.is_pressed('w'):   # Forward
            x = 1.0
        elif keyboard.is_pressed('x'): # Backward
            x = -1.0

        if keyboard.is_pressed('a'):   # Left
            y = 1.0
        elif keyboard.is_pressed('d'): # Right
            y = -1.0

        if keyboard.is_pressed('t'):   # Up (+z)
            z = 1.0
        elif keyboard.is_pressed('b'): # Down (-z)
            z = -1.0

        # Angular motion
        if keyboard.is_pressed('i'):   # Pitch up
            x_ = 1.0
        elif keyboard.is_pressed('k'): # Pitch down
            x_ = -1.0

        if keyboard.is_pressed('j'):   # Yaw left
            z_ = 1.0
        elif keyboard.is_pressed('l'): # Yaw right
            z_ = -1.0

        # Publish the combined motion
        self.move_servo(x, y, z, x_, y_, z_, speed)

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