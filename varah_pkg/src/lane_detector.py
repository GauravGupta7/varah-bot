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

    base_speed = 0.7
    steering_multiplier = -1.2
    steer_slowdown = 0.4
    deadband = 0.04
    max_angular_z = 2.0
    min_speed_scale = 0.25
    min_area = 120.0 

    def __init__(self):
        """
        Constructor that initializes the publishers, subscribers, parameters 
        and topics at that start of node. 
        """
        rospy.init_node("varah_lane_detector", anonymous=True)

        self.line_offset = 0.0
        self.dir_target = 0.0
        self.lost_count = 0
        self.lost_frames_threshold = 5

        # Tune min_area in intensity-moment units (e.g., ~500 pixels * 255 = 127500)
        self.min_area = 50000.0

        # Velocity publisher topic
        self.cmd_vel_publisher = rospy.Publisher(
            self.CMD_VEL_TOPIC, Twist, queue_size=1
        )

        # Speed publisher topic
        self.speed_publisher = rospy.Publisher(
            self.VARAH_SPEED_TOPIC, Float32, queue_size=1
        )

        # Direction publisher topic
        self.direction_publisher = rospy.Publisher(
            self.VARAH_DIRECTION_TOPIC, Float32, queue_size=1
        )

        self.bridge = CvBridge()

        # Subscriber to get the images from the camera
        self.varah_subscriber = rospy.Subscriber(
            name=self.CAMERA_TOPIC,
            data_class=Image,
            callback=self.varah_image_callback,
            queue_size=1,
        )

        rospy.on_shutdown(self.publish_stop)
        rospy.loginfo("Lane Detector Node initialized...")




    def varah_image_callback(self, image_data):
        """The callback function that converts ROS Image message to OpenCV 
        BGR and run lane processing."""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(image_data, "bgr8")
            self.process_image(cv_image)
        except CvBridgeError as e:
            rospy.logerr("CvBridge Error: %s", e)
            rospy.logerr("CvBridge Error, skipped image frame!")

    
    
    
    def publish_stop(self):
        """
        This function specifically stops the robot when the robot camera 
        is unable to find the strip on the path. This strategy help us in
        stopping the robot at the end of the path. 
        """
        stop_twist = Twist()
        stop_twist.linear.x = 0.0
        stop_twist.angular.z = 0.0
        self.cmd_vel_publisher.publish(stop_twist)
        self.speed_publisher.publish(0.0)
        self.direction_publisher.publish(0.0)

    

    
    
    def move_bot(self, M):
        """
        The function takes the image moments dictionary M and converts the 
        detected centroid offset into velocity and steering commands for the bot.

        Used variables/parameters:
        * deadband:    Small threshold where line_offset is ignored to avoid steering due
                       to tiny noise. 
        * dir_target:  Final clamped steering or turn command calculated (angular only) 
                       by scaling line_offset by the factor steering_multiplier.
        """

        # Here we check that the moments of the red strip. if moments 
        # of the red strip is < min_area for more than lost_frames_threshold 
        # frames then publish the stop commands to bring the bot to the halt...
        if M["m00"] < self.min_area:
            self.lost_count += 1
            if self.lost_count >= self.lost_frames_threshold:
                self.publish_stop()
                rospy.logdebug("Red line ended/lost (m00=%.1f) -> Stopping.", M["m00"])
            return

        # Reset the lost count to zero if a frame with red strip > min_area... 
        self.lost_count = 0

        # If line_offset is within tollerance, steer = 0, else calculate raw_steer
        # from deviation and clamp it withing safe range...
        if abs(self.line_offset) < self.deadband:
            self.dir_target = 0.0
        else:
            raw_steer = self.line_offset * self.steering_multiplier
            self.dir_target = max(
                -self.max_angular_z, min(self.max_angular_z, raw_steer)
            )

        # Calculating the slowdown_factor which will help us reduce
        # the speed at sharp turns, sharper turns means slower turn...
        slowdown_factor = max(
            self.min_speed_scale,
            1.0 - (abs(self.dir_target) * self.steer_slowdown),
        )
        cmd_speed = self.base_speed * slowdown_factor

        # Generating and publishing the message on the apt topic...
        twist = Twist()
        twist.linear.x = cmd_speed
        twist.angular.z = self.dir_target

        # Publishing...
        self.cmd_vel_publisher.publish(twist)
        self.speed_publisher.publish(cmd_speed)
        self.direction_publisher.publish(self.dir_target)





    def process_image(self, cv_image):
        """
        * line_offset: Normalized horizontal distance of the detected line centroid 
                       (cX) from image centre (128 here), ranging from -1 (leftmost) 
                       to +1 (rightmost).
        """
        resized = cv2.resize(
            cv_image,
            (256, 256),
            interpolation=cv2.INTER_AREA,
        )
        hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)

        lower_red1 = np.array([0, 70, 50], dtype=np.uint8)
        upper_red1 = np.array([10, 255, 255], dtype=np.uint8)

        lower_red2 = np.array([170, 70, 50], dtype=np.uint8)
        upper_red2 = np.array([179, 255, 255], dtype=np.uint8)

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        red_mask = cv2.bitwise_or(mask1, mask2)

        # Clean small noise and mask out top half (keep y: 128..256)
        kernel = np.ones((5, 5), np.uint8)
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
        cv2.rectangle(red_mask, (0, 0), (256, 128), 0, -1)

        M = cv2.moments(red_mask)

        cX = 128
        cY = 192
        if abs(M["m00"]) > 1e-5:
            cX = int(M["m10"] / M["m00"])
            cY = int(M["m01"] / M["m00"])

        rospy.logdebug("{%d,%d} m00=%.1f", cX, cY, M["m00"])

        # line_offset is the normalized 
        self.line_offset = (cX - 128.0) / 128.0
        self.move_bot(M)

if __name__ == "__main__":
    try:
        ImageProcessor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        cv2.destroyAllWindows()