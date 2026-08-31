#!/usr/bin/env python3

## Every Python node in ROS2 should include these lines
import rclpy
from rclpy.node import Node

## Import modules and the LaserScan message type
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from typing import Optional, List
from numpy import linspace, inf
from math import sin, pi, tanh
from sensor_msgs.msg import LaserScan

from geometry_msgs.msg import Twist


class Avoider(Node):
    '''
    '''
    def __init__(self):
        ''' 
        A constructor that initializes the parent class, subscriber, publisher
        and other parameters.
        '''
        ## Initialize parent class, giving it a name. The idiom is to use the `super()` class and it calls the
		## `Node` class's constructor.
        super().__init__('avoider')

        ## Set QoS profile for subscriber because we get an mismatch in Quality of Service (QOS)
        ## policies between the publishers and subscribers on the `/scan` topic. 
        subscriber_qos = QoSProfile(
            depth=10,  # Adjust the depth as needed
            reliability=QoSReliabilityPolicy.BEST_EFFORT  # Reference values:https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html
        )

        ## Create a subscriber, and assign it to a member variable. The call takes a type, 
        ## topic name, and the qos_profile argument.
        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_filter_callback,  qos_profile=subscriber_qos)

        ## Create a publisher, and assign it to a member variable. The call takes a type, 
		## topic name, and queue size.
        self.pub_scan = self.create_publisher(LaserScan, '/filtered_scan', 10)

        ## Create a publisher, and assign it to a member variable. The call takes a type, topic name, and queue size
        self.pub_cmd_vel = self.create_publisher(Twist,'/cmd_vel', 1) 
        
        ## We're going to assume that the robot is pointing up the x-axis, so that
		## any points with y coordinates further than half of the defined width (1 meter) 
        ## from the axis are not considered
        self.width = 1
        self.extent = self.width / 2.0

        ## We're going to assume that the robot should stop if it gets closer than 0.5 meters to an obstacle
        self.stop_distance = 0.5

        ## Log that we published something.  In ROS2, loggers are associated with nodes, and the idiom is to use the 
        ## get_logger() call to get the logger. This has functions  for each of the logging levels
        self.get_logger().info(
            f'The {self.__class__.__name__} class is up and running. Sending Twist commands to the Turtlebot.'
        )

        ## Make a Twist message. We're going to set all of the elements
        self.command = Twist()

        ## A Twist has three linear velocities (in meters per second), along each of the axes.
        ## For the turtlebot, it will only pay attention to the x velocity, since it can't
        ## directly move in the y or z direction
        self.command.linear.x = 0.0
        self.command.linear.y = 0.0
        self.command.linear.z = 0.0

        ## A Twist also has three rotational velocities (in radians per second).
        ## The turtlebot will only respond to rotations around the z (vertical) axis
        self.command.angular.x = 0.0
        self.command.angular.y = 0.0
        self.command.angular.z = 0.0 

        ## Log that we published something.  In ROS2, loggers are associated with nodes, and
		## the idiom is to use the get_logger() call to get the logger.  This has functions
		## for each of the logging levels.
        self.get_logger().info("Publishing the filtered scan and twist messages. Use RViz to visualize.")
    
    def scan_filter_callback(self,msg: LaserScan) -> None:
        '''
        Callback function to deal with incoming LaserScan messages.

        Args:
            msg (LaserScan): The Turtlebot Scan message.

        Publisher:
		    msg (LaserScan): Filtered scan.
            msg (Twist): Twist message to control the robot's movement.
        '''

        ## Figure out the angles of the scan.  We're going to do this each time,
		## in case we're subscribing to more than one laser, with different numbers of beams
        angles = linspace(msg.angle_min, msg.angle_max, len(msg.ranges))

        ## Work out the y coordinates of the ranges
        points = [r * sin(theta) if (theta < pi/2 or theta > 3*pi/2) else inf for r,theta in zip(msg.ranges, angles)]
        
        ## If we're close to the x axis, keep the range, otherwise use inf, which means "no return"
        new_ranges = [r if abs(y) < self.extent else inf for r,y in zip(msg.ranges, points)]

        ## Substitute in the new ranges in the original message, and republish it
        msg.ranges = new_ranges

        ## Work out how far we are from the nearest obstacle, and use that to set the
        ## linear velocity of the robot.  If we're too close, we stop.
        delta = min(new_ranges) - self.stop_distance
        self.command.linear.x = tanh(delta) if (delta > 0.05 or delta < -0.05) else 0.0

        ## Publish the filtered scan and the Twist message to control the robot's movement
        self.pub_scan.publish(msg)
        self.pub_cmd_vel.publish(self.command)

## The idiom in ROS2 is to use a function to do all of the setup and work.  This
## function is referenced in the setup.py file as the entry point of the node when
## we're running the node with ros2 run.  The function should have one argument, for
## passing command line arguments, and it should default to None.
def main(args: Optional[List[str]] = None) -> None:
    ## Initialize rclpy.  We should do this every time.
    rclpy.init(args=args)

    ## Declare object from the `Avoider` class
    avoider = Avoider()

    ## The spin() call gives control over to ROS2, and it now takes a Node-derived
	## class as a parameter.
    rclpy.spin(avoider)

    ## Make sure we shutdown everything cleanly.  This should happen, even if we don't
	## include this line, but you should do it anyway.
    avoider.destroy_node()
    rclpy.shutdown()

## If we run the node as a script, then we're going to start here.
if __name__ == '__main__':
	## The idiom in ROS2 is to set up a main() function and to call it from the entry
	## point of the script.
	main()
