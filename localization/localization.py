#!/usr/bin/env python3

# python linear algebra library
import numpy as np

# library for interacting with ROS and TF tree
import rclpy
from rclpy.node import Node
import rclpy.time 
import tf2_ros

# ROS message types we need to use
from sensor_msgs.msg import NavSatFix, Imu

# SE3 library for handling poses and TF tree
from util.SE3 import SE3
from util.SO3 import SO3


class Localization(Node):
    pose: SE3

    def __init__(self):
        super().__init__('localization')
        # create subscribers for GPS and IMU data, linking them to our callback functions
        self.create_subscription(NavSatFix, 'gps/fix',  self.gps_callback, 1)
        self.create_subscription(Imu, 'imu/data_raw', self.imu_callback, 1)
        # create a transform broadcaster for publishing to the TF tree
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # initialize pose to all zeros
        self.pose = SE3()
        self.origin = None

    def gps_callback(self, msg: NavSatFix):
        """
        This function will be called every time this node receives a NavSatFix message
        on the /gps topic. It should read the GPS location from the given NavSatFix message,
        convert it to cartesian coordinates, store that value in `self.pose`, then publish
        that pose to the TF tree.
        """
        ref = np.array([38.4227303, -110.7847932])
        current_pos = np.array([msg.latitude, msg.longitude])
        cartesian = self.spherical_to_cartesian(current_pos, ref)
        self.pose = SE3(cartesian, self.pose.rotation)


        self.pose.publish_to_tf_tree(
            tf_broadcaster=self.tf_broadcaster,
            parent_frame='map',
            child_frame ='base_link',
            timestamp= self.get_clock().now()
        )

        #

    def imu_callback(self, msg: Imu):
        """
        This function will be called every time this node receives an Imu message
        on the /imu topic. It should read the orientation data from the given Imu message,
        store that value in `self.pose`, then publish that pose to the TF tree.
        """
        if len(msg.orientation_covariance) > 0 and msg.orientation_covariance[0] == -1.0:
            self.get_logger().warn("imu message received but covariance is -1")
            return
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        q = np.array([qx,qy,qz,qw])

        self.pose = SE3.from_pos_quat(self.pose.position, q)
    

        self.pose.publish_to_tf_tree(
            tf_broadcaster=self.tf_broadcaster,
            parent_frame='map',
            child_frame = 'base_link',
            timestamp = self.get_clock().now()
        )
        
    @staticmethod
    def spherical_to_cartesian(spherical_coord: np.ndarray, reference_coord: np.ndarray) -> np.ndarray:
        """
        This is a utility function that should convert spherical (latitude, longitude)
        coordinates into cartesian (x, y, z) coordinates using the specified reference point
        as the center of the tangent plane used for approximation.
        :param spherical_coord: the spherical coordinate to convert,
                                given as a numpy array [latitude, longitude]
        :param reference_coord: the reference coordinate to use for conversion,
                                given as a numpy array [latitude, longitude]
        :returns: the approximated cartesian coordinates in meters, given as a numpy array [x, y, z]
        """
        latitude, longitude = spherical_coord[0], spherical_coord[1]
        latitude_o, longitude_o = reference_coord[0], reference_coord[1]
        
        latitude = np.radians(latitude)
        longitude = np.radians(longitude)
        latitude_o = np.radians(latitude_o)
        longitude_o = np.radians(longitude_o)


        radius_earth = 6371000
        x = radius_earth*(longitude - longitude_o)*np.cos(latitude_o)
        y= radius_earth*(latitude-latitude_o)
        z = 0

        return np.array([x ,y ,z])
def main():
    # initialize the node
    rclpy.init()

    # create and start our localization system
    localization = Localization()

    # let the callback functions run asynchronously in the background
    rclpy.spin(localization)

    rclpy.shutdown()


if __name__ == "__main__":
    main()