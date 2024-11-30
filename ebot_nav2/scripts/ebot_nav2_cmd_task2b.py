#!/usr/bin/env python3

'''
*****************************************************************************************
*
*        		===============================================
*           		    Logistic coBot (LB) Theme (eYRC 2024-25)
*        		===============================================
*
*  This script used to implement Task 2B of Logistic coBot (LB) Theme (eYRC 2024-25).
*
*****************************************************************************************
'''

# Team ID:          [ LB_2693 ]
# Author List:		[ Ashutosh Singh ]
# Filename:		    nav2_cmd_task2B.py
# Functions:        [ nav_process ]
# Nodes:		    publishing and subscribing node
#			        Publishing Topics  - [ None ]
#                   Subscribing Topics - [ None ]

################### IMPORT MODULES #######################
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
import sys
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped
from tf_transformations import euler_from_quaternion, quaternion_from_euler
import time

from payload_service.srv import PayloadSW
from ebot_docking.srv import DockSw


class ebot_nav(Node):
    def __init__(self):
        '''
        Description:    Initializes the ROS2 node, sets the robot's initial pose, and defines goal positions. A timer triggers the `nav_process()` function every 1 ms.
        '''
        super().__init__('ebot_navigation')     # Calls the parent Node constructor to initialize the node with the name 'ebot_navigation'
        self.get_logger().info('Hello from Node : Node ebot_navigation ')

        processing_rate = 0.01
        self.timer = self.create_timer(processing_rate, self.nav_process)  # This will call the nav_process function every 1 millisecond

        self.payload_req_cli  = self.create_client(PayloadSW, '/payload_sw')  # Initialize the payload service client
        while not self.payload_req_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Payload service not available, waiting again...')

        self.dock_client = self.create_client(DockSw,'/dock_control')
        while not self.dock_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('docking service not available, waiting again...')

        ############ Constructor VARIABLES/OBJECTS ############
        self.drop_point = [0.37, -2.49, 3.14]
        self.conveyor1_pose = [ 2.7,  2.55, -1.57]
        self.conveyor2_pose = [ -4.4,  2.89, -1.57]
        
        self.navigator = BasicNavigator()

        self.goal_poses = [
            self.drop_point,
            self.conveyor1_pose,
            self.drop_point,
            self.conveyor2_pose,
        ]

        initial_pose = PoseStamped()
        initial_pose.header.frame_id = 'map'
        initial_pose.header.stamp = self.navigator.get_clock().now().to_msg()
        initial_pose.pose.position.x = 1.839801
        initial_pose.pose.position.y = -9.049938
        initial_pose.pose.position.z = 0.054527
        initial_pose.pose.orientation.x = 0.001148
        initial_pose.pose.orientation.y = 0.000007
        initial_pose.pose.orientation.z = 3.140001
        initial_pose.pose.orientation.w = 0.9999999998021886
        self.navigator.setInitialPose(initial_pose)
        self.navigator.waitUntilNav2Active()

        self.nav_done = False
    
    def payload_service(self, receive_state, drop_state):
        '''
            Description:    payload_service function is used to perform payload operation.
        '''
    
        req = PayloadSW.Request()
        req.receive = receive_state
        req.drop  = drop_state       

        self.payload_req_cli.call_async(req)

    # def dock_serivce(self, orientaition):

    #     '''
    #         Description:    dock_serivce function is used to perform docking operation.
    #     '''
    #     dock_request = DockSw.Request()
    #     dock_request.linear_dock = True
    #     dock_request.orientation_dock = True
    #     dock_request.orientation = orientaition

    #     future = self.dock_client.call_async(dock_request)
    #     rclpy.spin_until_future_complete(self,future=future,executor=None,timeout_sec=3.0)
    #     self.response = True
    def dock_serivce(self, orientaition):

        '''
            Description:    dock_serivce function is used to perform docking operation.
        '''
        dock_request = DockSw.Request()
        dock_request.linear_dock = True
        dock_request.orientation_dock = True
        dock_request.orientation = orientaition

        future = self.dock_client.call_async(dock_request)
        rclpy.spin_until_future_complete(self,future=future)
        if future.done() and future.result() is not None:
            self.dock_response = future.result()
            print(f"Dock Response: {self.dock_response}")
        else:
            print("Failed to get a response from dock service.")
            if future.exception():
                raise future.exception()

    def nav_process(self):
        '''
        Description:    Handles navigation by sending goals from `goal_poses`. Monitors feedback for ETA, cancels the task if it exceeds 600 seconds, and logs the result.
        '''
        for positions in range(len(self.goal_poses)):
            goal_pose = PoseStamped()
            goal_pose.header.frame_id = 'map'
            goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()

            goal_pose.pose.position.x = self.goal_poses[positions][0]
            goal_pose.pose.position.y = self.goal_poses[positions][1]

            roll = 0
            pitch = 0
            yaw = self.goal_poses[positions][2]
            quaternion = quaternion_from_euler(roll, pitch, yaw)
            goal_pose.pose.orientation.x = quaternion[0]
            goal_pose.pose.orientation.y = quaternion[1]
            goal_pose.pose.orientation.z = quaternion[2]
            goal_pose.pose.orientation.w = quaternion[3]

            self.navigator.goToPose(goal_pose)

            i = 0
            while not self.navigator.isTaskComplete():
                i += 1
                feedback = self.navigator.getFeedback()
                if feedback and i % 5 == 0:
                    print('Estimated time of arrival: ' + '{0:.0f}'.format(
                        Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9)
                        + ' seconds.')

                    # Some navigation timeout to demo cancellation
                    if Duration.from_msg(feedback.navigation_time) > Duration(seconds=600.0):
                        self.navigator.cancelTask()

            # Do something depending on the return code
            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                print('Goal succeeded!')
                print(quaternion)
                if self.goal_poses[positions] == self.drop_point:
                    self.payload_service(receive_state=True, drop_state= False)
                elif self.goal_poses[positions] == self.conveyor1_pose or self.goal_poses[positions] == self.conveyor2_pose:
                    self.dock_serivce(orientaition= -1.57)
                    if self.dock_response == True:
                        self.payload_service(receive_state=False, drop_state= True)


            elif result == TaskResult.CANCELED:
                print('Goal was canceled!')
            elif result == TaskResult.FAILED:
                print('Goal failed!')
            else:
                print('Goal has an invalid return status!')

            time.sleep(2)
        self.get_logger().info('Navigation process completed, shutting down.')
        self.nav_done = True  # Set flag to true after tasks are done
        self.timer.cancel()   # Stop the timer


def main():
    '''
    Description:    Main function which creates a ROS2 node and spins for the ebot_nav class to perform its task 1a    
    '''
    rclpy.init(args=sys.argv)

    nav_node = ebot_nav()

    while rclpy.ok() and not nav_node.nav_done:  # Continue only if navigation is not yet done
        rclpy.spin_once(nav_node, timeout_sec=0.1)  # Spin for a short duration to allow node to process events

    nav_node.destroy_node()
    rclpy.shutdown()  # Clean shutdown after navigation is done


if __name__ == '__main__':
    main()
