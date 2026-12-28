#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class Rotate180(Node):
    def __init__(self):
        super().__init__('rotate180')
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, '/image_raw_upright', 10)
        self.sub = self.create_subscription(Image, '/image_raw', self.cb, 10)
        self.get_logger().info('rotate180 started: /image_raw -> /image_raw_upright')

    def cb(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        img = cv2.rotate(img, cv2.ROTATE_180)
        out = self.bridge.cv2_to_imgmsg(img, encoding=msg.encoding)
        out.header = msg.header
        self.pub.publish(out)

def main(args=None):
    rclpy.init(args=args)
    node = Rotate180()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
