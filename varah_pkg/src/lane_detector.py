#!/usr/bin/env python

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class ImageProcessor:
    def __init__(self):
        # Initialize the ROS node...
        rospy.init_node("varah_lane_detector", anonymous=True)

        # Creating the CvBridge...
        self.bridge = CvBridge()

        # Subscribing the camera topic...
        self.varah_subscriber = rospy.Subscriber(
            name="/varah/camera/image_raw",
            data_class=Image,
            callback=self.varah_image_callback
        )

        rospy.loginfo("Color Object Detector Node initialized...")
    
    def varah_image_callback(self, image_data):
        """
        Callback invoked after the subscriber receives an image. 
        1. Converts the image into openCV usable format. 
        2. Triggers the call to other function for contour detection.
        """
        rospy.loginfo("You are inside callback")
        try:
            # Convert ROS Image message to OpenCV BGR image
            cv_image = self.bridge.imgmsg_to_cv2(image_data, "bgr8")
        except CvBridgeError as e:
            rospy.logerr("CvBridge Error: %s", e)
            return
        
        processed = self.varah_draw_contours(cv_image)
        self.show_image("Varah Lane Contours", processed)
    
    def varah_draw_contours(self, img):
        """
        1. Convert the image into grayscale. 
        2. Draw contours on the image.
        """
        # Converting to grayscale image...
        gray_img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        # Drawinc contours on the image...
        _, thresh = cv2.threshold(gray_img, 127, 255, 0)
        _, contours, _ = cv2.findContours(
            thresh, 
            cv2.RETR_TREE, 
            cv2.CHAIN_APPROX_NONE
        )
        cv2.drawContours(img, contours, -1, (255, 255, 0), 3)
        return img
    
    def show_image(self, window_name, img):
        """Display an OpenCV image in a GUI window for quick local debugging."""
        if img is None or img.size == 0:
            return
        cv2.imshow(window_name, img)
        # waitKey(1) lets OpenCV process GUI events and refresh the window
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            rospy.signal_shutdown("Quit requested from OpenCV window")


if __name__ == "__main__":
    try:
        ImageProcessor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        cv2.destroyAllWindows()
