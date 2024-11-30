#!/usr/bin/python3
# -*- coding: utf-8 -*-

'''
*****************************************************************************************
*
*        		===============================================
*           		    Logistic coBot (LB) Theme (eYRC 2024-25)
*        		===============================================
*
*  This script should be used to implement Task 1C of Logistic coBot (LB) Theme (eYRC 2024-25).
*
*  This software is made available on an "AS IS WHERE IS BASIS".
*  Licensee/end user indemnifies and will keep e-Yantra indemnified from
*  any and all claim(s) that emanate from the use of the Software or
*  breach of the terms of this agreement.
*
*****************************************************************************************
'''

# Team ID:          [ LB_2693 ]
# Author List:		[ Ashutosh Singh ]
# Filename:		    task1c.py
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
from rclpy.callback_groups import ReentrantCallbackGroup
from pymoveit2 import MoveIt2
from pymoveit2.robots import ur5
from linkattacher_msgs.srv import AttachLink,DetachLink

class arm_manipulation(Node):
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
        Description:    Initialization of class ebot_nav
                        All classes have a function called __init__(), which is always executed when the class is being initiated.
                        The __init__() function is called automatically every time the class is being used to create a new object.
        '''
        super().__init__('Arm_manupulator')
        self.get_logger().info('Hello form Node : Node Arm_manupulator ')

        # Declare parameters for collision object handling
        self.declare_parameter("action", "add")
        for i, mesh_config in enumerate(self.DEFAULT_MESH_CONFIGS):
            self.declare_parameter(f"mesh_{i}_filepath", path.join(path.dirname(path.realpath(__file__)), "../../pymoveit2/examples/assets", mesh_config["filepath"]))
            self.declare_parameter(f"mesh_{i}_position", mesh_config["position"])
            self.declare_parameter(f"mesh_{i}_quat_xyzw", mesh_config["quat_xyzw"])

        self.handle_collision_object()   
        processing_rate=0.01
        self.timer=self.create_timer(processing_rate,self.moveit_process)
        self.object= ["box1","box49","box3"]

    def attachlink_service(self,id):
        print(id)
        attach_client =self.create_client(AttachLink, '/GripperMagnetON')

        while not attach_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('EEF service not available, waiting again...')

        attach_request=AttachLink.Request()
        attach_request.model1_name= id
        attach_request.link1_name = 'link'
        attach_request.model2_name= 'ur5'
        attach_request.link2_name = 'wrist_3_link'
        attach_client.call_async(attach_request)

    def detachlink_service(self,id):
        detach_client =self.create_client(DetachLink, '/GripperMagnetOFF')

        while not detach_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('EEF service not available, waiting again...')

        detach_request=DetachLink.Request()
        detach_request.model1_name= id
        detach_request.link1_name = 'link'
        detach_request.model2_name= 'ur5'
        detach_request.link2_name = 'wrist_3_link'
        detach_client.call_async(detach_request)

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


    def moveit_process(self):
        point=[[-1.32645023, -1.50098316, 1.3962634, -3.01941961, -1.81514242, 3.14159265],          #position one
           [0.0, -2.39, 2.4, -3.15, -1.58,3.15],          #initial
           [0.01745329, -2.04203522, -0.9250245, -3.31612558, -1.57079633, 3.14159265],     #drop
           [0.0, -2.39, 2.4, -3.15, -1.58,3.15],          #initial
           [-0.43633231, -0.50614548, 1.1693706, -2.19911486, -1.57079633, 2.70526034],    #2
           [0.0, -2.39, 2.4, -3.15, -1.58,3.15],          #initial
           [0.01745329, -2.04203522, -0.9250245, -3.31612558, -1.57079633, 3.14159265],     #drop
           [0.0, -2.39, 2.4, -3.15, -1.58,3.15],          #initial
           [ 0.40142573, -0.54105207, 1.30899694, -2.3387412, -1.55334303, 3.56047167],
           [0.0, -2.39, 2.4, -3.15, -1.58,3.15],          #initial
           [0.01745329, -2.04203522, -0.9250245, -3.31612558, -1.57079633, 3.14159265],     #drop
           [0.0, -2.39, 2.4, -3.15, -1.58,3.15],          #initial
           ]
           
        # Declare parameter for joint positions
        # node.declare_parameter(
        #     "joint_positions",
        #     point[2],
            
        # )
        # print(i)

        # Create callback group that allows execution of callbacks in parallel without restrictions
        callback_group = ReentrantCallbackGroup()

        # Create MoveIt 2 interface
        moveit2 = MoveIt2(
            node=self,
            joint_names=ur5.joint_names(),
            base_link_name=ur5.base_link_name(),
            end_effector_name=ur5.end_effector_name(),
            group_name=ur5.MOVE_GROUP_ARM,
            callback_group=callback_group,
        )

        # Spin the node in background thread(s)
        executor = rclpy.executors.MultiThreadedExecutor(2)
        executor.add_node(self)
        executor_thread = Thread(target=executor.spin, daemon=True, args=())
        executor_thread.start()

        # Get parameter
        # joint_positions = (
        #     node.get_parameter("joint_positions").get_parameter_value().double_array_value
        # )
        increment = 0

        for i in range(len(point)):

            # Move to joint configuration 
            self.get_logger().info(f"Moving to {{joint_positions: {list(point[i])}}}")
            moveit2.move_to_configuration(point[i])
            moveit2.wait_until_executed()
            time.sleep(1)

            # Check if increment is within bounds
            if increment < len(self.object):
                if point[i] in [[-1.32645023, -1.50098316, 1.3962634, -3.01941961, -1.81514242, 3.14159265], 
                                [-0.43633231, -0.50614548, 1.1693706, -2.19911486, -1.57079633, 2.70526034],
                                [ 0.40142573, -0.54105207, 1.30899694, -2.3387412, -1.55334303, 3.56047167]]:
                    try:
                        self.attachlink_service(self.object[increment])
                    except Exception as e:
                        self.get_logger().error(f"Error during attach: {e}")
                elif point[i] == [0.01745329, -2.04203522, -0.9250245, -3.31612558, -1.57079633, 3.14159265]:
                    try:
                        self.detachlink_service(self.object[increment])
                        increment += 1
                    except Exception as e:
                        self.get_logger().error(f"Error during detach: {e}")

            else:
                self.get_logger().error("No more objects to attach or detach.")


        rclpy.shutdown()
        exit(0)


def main():
    '''
    Description:    Main function which creates a ROS node and spin around for the aruco_tf class to perform it's task
    '''

    rclpy.init(args=sys.argv)                                       # initialisation

    arm_node = arm_manipulation()                                   # creating a new object for class 'aruco_tf'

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