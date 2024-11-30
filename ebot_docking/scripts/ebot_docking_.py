#!/usr/bin/env python3

## Overview

# ###
# This ROS2 script is designed to control a robot's docking behavior with a rack. 
# It utilizes odometry data, ultrasonic sensor readings, and provides docking control through a custom service. 
# The script handles both linear and angular motion to achieve docking alignment and execution.
# ###

# Import necessary ROS2 packages and message types
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf_transformations import euler_from_quaternion
from ebot_docking.srv import DockSw  
import math, statistics

# Define a class for your ROS2 node
class MyRobotDockingController(Node):

    def __init__(self):
        # Initialize the ROS2 node with a unique name
        super().__init__('my_robot_docking_controller')

        # Create a callback group for managing callbacks
        self.callback_group = ReentrantCallbackGroup()

        # Subscribe to odometry data for robot pose information
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odometry_callback, 10)

        # Subscribe to ultrasonic sensor data for distance measurements
        self.ultrasonic_rl_sub = self.create_subscription(Range, '/ultrasonic_rl/scan', self.ultrasonic_rl_callback, 10)
        self.ultrasonic_rr_sub = self.create_subscription(Range, '/ultrasonic_rr/scan', self.ultrasonic_rr_callback, 10)


        # Create a ROS2 service for controlling docking behavior, can add another custom service message
        self.dock_control_srv = self.create_service(DockSw, 'dock_control', self.dock_control_callback, callback_group=self.callback_group)

        # Create a publisher for sending velocity commands to the robot
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Initialize all  flags and parameters here
        self.is_docking = False
        self.robot_pose = [0.0, 0.0, 0.0]
        self.p_control = 1.0
        self.Angle_control = 0.0
        self.angle_aligned = False
        self.angle_aligning = False
        self.dock_aligned = False

        self.orientation = None
        self.usrleft_value = None
        self.usrright_value = None
        #
        # 
        #
        #
        #
        #
        
        # Initialize a timer for the main control loop
        self.controller_timer = self.create_timer(0.1, self.controller_loop)

    # Callback function for odometry data
    def odometry_callback(self, msg):
        # Extract and update robot pose information from odometry message
        self.robot_pose[0] = msg.pose.pose.position.x
        self.robot_pose[1] = msg.pose.pose.position.y
        quaternion_array = msg.pose.pose.orientation
        orientation_list = [quaternion_array.x, quaternion_array.y, quaternion_array.z, quaternion_array.w]
        _, _, yaw = euler_from_quaternion(orientation_list)
        self.robot_pose[2] = yaw

    # Callback function for the left ultrasonic sensor
    def ultrasonic_rl_callback(self, msg):
        self.usrleft_value = msg.range
    # Callback function for the right ultrasonic sensor
    def ultrasonic_rr_callback(self, msg):
        self.usrright_value = msg.range

    # Utility function to normalize angles within the range of -π to π (OPTIONAL)
    def normalize_angle(self, angle):
        kp_yaw = 1.0
        Target = angle
        while self.angle_aligning:
            print(f"current orientation:{self.robot_pose[2]}")
            error_Angle = Target - self.robot_pose[2]
            print(f"error angle:{error_Angle}")
            self.Angle_control = kp_yaw * error_Angle

            msg =Twist()
            msg.linear.x = 0.0
            msg.linear.y = 0.0
            msg.linear.z = 0.0

            msg.angular.x = 0.0
            msg.angular.y = 0.0
            msg.angular.z = self.Angle_control

            self.vel_pub.publish(msg)

            if abs(error_Angle) <= 0.01:

                msg =Twist()
                msg.linear.x = 0.0
                msg.linear.y = 0.0
                msg.linear.z = 0.0

                msg.angular.x = 0.0
                msg.angular.y = 0.0
                msg.angular.z = 0.0

                self.vel_pub.publish(msg)
                self.get_logger().info("Angle Aligned...")
                self.angle_aligned = True
                self.angle_aligning = False
                return

    # Main control loop for managing docking behavior

    def controller_loop(self):

        # The controller loop manages the robot's linear and angular motion 
        # control to achieve docking alignment and execution
        if self.is_docking:
            if not self.angle_aligned:
                self.normalize_angle(angle=self.orientation)
            self.get_logger().info("Waiting for alignment...")
            TargetRange = 0.22
            currRange = statistics.mean([self.usrleft_value, self.usrright_value])
            kp_dock = 1.0
            error = TargetRange - currRange

            self.p_control = kp_dock * error

            msg =Twist()
            msg.linear.x = self.p_control
            msg.linear.y = 0.0
            msg.linear.z = 0.0

            msg.angular.x = 0.0
            msg.angular.y = 0.0
            msg.angular.z = 0.0

            self.vel_pub.publish(msg)

            if currRange <= TargetRange:
                msg =Twist()
                msg.linear.x = 0.0
                msg.linear.y = 0.0
                msg.linear.z = 0.0

                msg.angular.x = 0.0
                msg.angular.y = 0.0
                msg.angular.z = 0.0

                self.vel_pub.publish(msg)
                self.is_docking = False
                self.get_logger().info("Doking Done...")
                self.dock_aligned = True
                
            

    # Callback function for the DockControl service
    def dock_control_callback(self, request, response):
        # Extract desired docking parameters from the service request
        #
        self.orientation =request.orientation
        print(f"requested orientation:{self.orientation}")
        # Reset flags and start the docking process
        #
        self.is_docking = True
        self.angle_aligning = True

        # Log a message indicating that docking has started
        self.get_logger().info("Docking started!")

        # Create a rate object to control the loop frequency
        rate = self.create_rate(2, self.get_clock())

        # Wait until the robot is aligned for docking
        while not self.dock_aligned:
            self.get_logger().info("Waiting for alignment...")
            rate.sleep()

        # Set the service response indicating success
        response.success = True
        response.message = "Docking control initiated"
        return response

# Main function to initialize the ROS2 node and spin the executor
def main(args=None):
    rclpy.init(args=args)

    my_robot_docking_controller = MyRobotDockingController()

    executor = MultiThreadedExecutor()
    executor.add_node(my_robot_docking_controller)

    executor.spin()

    my_robot_docking_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
