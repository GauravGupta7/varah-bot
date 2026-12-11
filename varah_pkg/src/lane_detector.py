#!/usr/bin/env python

import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist
import numpy as np


class ImageProcessor:
    CAMERA_TOPIC = "/varah/camera/image_raw"
    CMD_VEL_TOPIC = "/cmd_vel"
    VARAH_SPEED_TOPIC = "/varah/speed"
    VARAH_DIRECTION_TOPIC = "/varah/direction"

    base_speed = 0.4
    steering_multiplier = -0.8
    steer_slowdown = 0.4
    deadband = 0.04
    max_angular_z = 1.0
    min_speed_scale = 0.25
    min_area = 150.0 

    def __init__(self):
        rospy.init_node("varah_lane_detector", anonymous=True)

        self.cmd_vel_publisher = rospy.Publisher(
            self.CMD_VEL_TOPIC, Twist, queue_size=1
        )
        self.speed_publisher = rospy.Publisher(
            self.VARAH_SPEED_TOPIC, Float32, queue_size=1
        )
        self.direction_publisher = rospy.Publisher(
            self.VARAH_DIRECTION_TOPIC, Float32, queue_size=1
        )

        self.bridge = CvBridge()

        self.varah_subscriber = rospy.Subscriber(
            name=self.CAMERA_TOPIC,
            data_class=Image,
            callback=self.varah_image_callback,
            queue_size=1,
        )

        rospy.loginfo("Lane Detector Node initialized...")

    def varah_image_callback(self, image_data):
        """Convert ROS Image message to OpenCV BGR and run lane processing."""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(image_data, "bgr8")
            self.process_image(cv_image)
        except CvBridgeError as e:
            rospy.logerr("CvBridge Error: %s", e)
            rospy.logerr("CvBridge Error, skipped image frame!")

    def process_image(self, cv_image):
        """Compute line offset from bottom-half moments and publish /cmd_vel."""
        # Downscale to 256x256
        resized = cv2.resize(
            cv_image,
            (256, 256),
            interpolation=cv2.INTER_AREA,
        )
        hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)

        # Red wraps around 0/180 in OpenCV HSV (H: 0..179, S: 0..255, V: 0..255)
        lower_red1 = np.array([0, 70, 50], dtype=np.uint8)
        upper_red1 = np.array([10, 255, 255], dtype=np.uint8)

        lower_red2 = np.array([170, 70, 50], dtype=np.uint8)
        upper_red2 = np.array([179, 255, 255], dtype=np.uint8)

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        red_mask = cv2.bitwise_or(mask1, mask2)

        # Blur/clean noise and mask out top half (keep y: 128..256)
        red_mask = cv2.GaussianBlur(red_mask, (7, 7), 0)
        
        # Compute centroid of white pixels in active ROI
        M = cv2.moments(red_mask)

        # Inside process_image, after computing M = cv2.moments(red_mask):
        if M["m00"] < self.min_area:
            stop_twist = Twist()
            stop_twist.linear.x = 0.0
            stop_twist.angular.z = 0.0
            self.cmd_vel_publisher.publish(stop_twist)
            self.speed_publisher.publish(0.0)
            self.direction_publisher.publish(0.0)
            rospy.logdebug("Red line ended/lost (area=%.1f) -> Stopping.", M["m00"])
            return

        cX = 128
        cY = 192
        if M["m00"] != 0:
            cX = int(M["m10"] / M["m00"])
            cY = int(M["m01"] / M["m00"])

        rospy.logdebug("{%d,%d}", cX, cY)

        # Normalized horizontal offset in [-1.0, 1.0]
        self.line_offset = (cX - 128.0) / 128.0

        # Steering command with small center deadband and clamp
        if abs(self.line_offset) < self.deadband:
            self.dir_target = 0.0
        else:
            raw_steer = self.line_offset * self.steering_multiplier
            self.dir_target = max(
                -self.max_angular_z, min(self.max_angular_z, raw_steer)
            )

        # Slow down smoothly on sharper turns while keeping a safe minimum speed
        slowdown_factor = max(
            self.min_speed_scale,
            1.0 - (abs(self.dir_target) * self.steer_slowdown),
        )
        cmd_speed = self.base_speed * slowdown_factor

        # Publish /cmd_vel for Gazebo's differential drive plugin
        twist = Twist()
        twist.linear.x = cmd_speed
        twist.angular.z = self.dir_target
        self.cmd_vel_publisher.publish(twist)

        # Publish auxiliary speed and direction topics
        self.speed_publisher.publish(cmd_speed)
        self.direction_publisher.publish(self.dir_target)


if __name__ == "__main__":
    try:
        ImageProcessor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        cv2.destroyAllWindows()