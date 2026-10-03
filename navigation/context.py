from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np
import rclpy
from rclpy.publisher import Publisher
from rclpy.subscription import Subscription
from rclpy.node import Node
import tf2_ros
from geometry_msgs.msg import Twist
from mrover_autonomy_starter.msg import StarterProjectTag

from util.SE3 import SE3
from visualization_msgs.msg import Marker

class Context:
    node: Node
    tf_buffer: tf2_ros.Buffer
    tf_listener: tf2_ros.TransformListener
    vel_cmd_publisher: Publisher
    vis_publisher: Publisher
    fid_listener: Subscription

    # Use these as the primary interfaces in states
    rover: Rover
    env: Environment
    disable_requested: bool

    def setup(self, node: Node):
        self.node = node
        self.tf_buffer = tf2_ros.Buffer()

        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)
        self.vel_cmd_publisher = node.create_publisher(Twist, "cmd_vel", 1)
        self.vis_publisher = node.create_publisher(Marker, "nav_vis", 1)
        self.rover = Rover(self)
        self.env = Environment(self, None)
        self.disable_requested = False

        self.fid_listener = node.create_subscription(StarterProjectTag, "/tag", self.env.receive_fid_data, 1)


@dataclass
class Rover:
    """
    Context class to represent the rover
    Includes functions to drive the rover and information on its pose
    """
    ctx: Context

    def get_pose(self) -> Optional[SE3]:
        try:
            return SE3.from_tf_tree(self.ctx.tf_buffer, "map", "base_link")
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ):
            return None

    def send_drive_command(self, twist: Twist):
        self.ctx.vel_cmd_publisher.publish(twist)
        

    def send_drive_stop(self):
        stop_twist = Twist()
        self.send_drive_command(stop_twist)


@dataclass
class Environment:
    """
    Context class to represent the rover's environment
    Information such as locations of fiducials or obstacles
    """

    ctx: Context
    fid_pos: Optional[StarterProjectTag]

    def receive_fid_data(self, message: StarterProjectTag):
       self.fid_pos = message         
        

    def get_fid_data(self) -> Optional[StarterProjectTag]:
        """
        Retrieves the last received message regarding fid pose
        if it exists, otherwise returns None
        """
        return self.fid_pos