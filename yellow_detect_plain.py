## License: Apache 2.0. See LICENSE file in root directory.
## Copyright(c) 2015-2017 RealSense, Inc. All Rights Reserved.


import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as msg_Image
from cv_bridge import CvBridge
import numpy as np
import cv2


COLOR_TOPIC = '/camera/camera/color/image_raw'
DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'

H_MIN, H_MAX = 15, 35
S_MIN, S_MAX = 100, 255
V_MIN, V_MAX = 80, 255

MIN_AREA = 1500
MAX_OBJECTS = 5
DEPTH_WINDOW = 5

USE_HOUGH = False
TUNING = True


class ImageListener(Node):
    def __init__(self):
        super().__init__('yellow_detect')
        self.bridge = CvBridge()
        self.create_subscription(msg_Image, COLOR_TOPIC, self.imageColorCallback, 1)
        self.create_subscription(msg_Image, DEPTH_TOPIC, self.imageDepthCallback, 1)
        self.color_image = None
        self.depth_image = None

    def imageColorCallback(self, data):
        self.color_image = self.bridge.imgmsg_to_cv2(data, 'bgr8')

    def imageDepthCallback(self, data):
        self.depth_image = self.bridge.imgmsg_to_cv2(data, data.encoding)


def nothing(x):
    pass


def create_tuning_window():
    cv2.namedWindow('tuning', cv2.WINDOW_NORMAL)
    cv2.createTrackbar('H min', 'tuning', H_MIN, 179, nothing)
    cv2.createTrackbar('H max', 'tuning', H_MAX, 179, nothing)
    cv2.createTrackbar('S min', 'tuning', S_MIN, 255, nothing)
    cv2.createTrackbar('S max', 'tuning', S_MAX, 255, nothing)
    cv2.createTrackbar('V min', 'tuning', V_MIN, 255, nothing)
    cv2.createTrackbar('V max', 'tuning', V_MAX, 255, nothing)
    cv2.createTrackbar('min area', 'tuning', MIN_AREA, 20000, nothing)


def read_tuning():
    if not TUNING:
        return (H_MIN, S_MIN, V_MIN), (H_MAX, S_MAX, V_MAX), MIN_AREA
    lower = (cv2.getTrackbarPos('H min', 'tuning'),
             cv2.getTrackbarPos('S min', 'tuning'),
             cv2.getTrackbarPos('V min', 'tuning'))
    upper = (cv2.getTrackbarPos('H max', 'tuning'),
             cv2.getTrackbarPos('S max', 'tuning'),
             cv2.getTrackbarPos('V max', 'tuning'))
    min_area = cv2.getTrackbarPos('min area', 'tuning')
    return lower, upper, min_area


def yellow_mask(color_image, lower, upper):
    hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(lower), np.array(upper))
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return mask


def read_distance(depth_image, color_shape, cx, cy):
    dh, dw = depth_image.shape[:2]
    ch, cw = color_shape[:2]
    x = int(cx * dw / cw)
    y = int(cy * dh / ch)
    r = DEPTH_WINDOW
    patch = depth_image[max(y - r, 0):y + r + 1, max(x - r, 0):x + r + 1]
    valid = patch[patch > 0]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def detect(color_image, depth_image, lower, upper, min_area):
    mask = yellow_mask(color_image, lower, upper)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    contours = [c for c in contours if cv2.contourArea(c) >= min_area]
    contours = sorted(contours, key=cv2.contourArea, reverse=True)[:MAX_OBJECTS]

    objects = []
    for c in contours:
        M = cv2.moments(c)
        if M['m00'] == 0:
            continue
        cx = int(M['m10'] / M['m00'])
        cy = int(M['m01'] / M['m00'])
        distance = read_distance(depth_image, color_image.shape, cx, cy)
        objects.append({'contour': c, 'center': (cx, cy), 'distance': distance})

    objects.sort(key=lambda o: o['center'][0])
    return objects, mask


def draw_hough_circles(color_image, mask, out):
    gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)
    gray = cv2.medianBlur(gray, 5)
    rows = gray.shape[0]
    circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, rows / 8,
                               param1=100, param2=30,
                               minRadius=10, maxRadius=200)
    if circles is not None:
        circles = np.uint16(np.around(circles))
        for i in circles[0, :]:
            center = (int(i[0]), int(i[1]))
            if mask[center[1], center[0]] == 0:
                continue
            cv2.circle(out, center, int(i[2]), (255, 0, 255), 2)


def draw_objects(out, objects):
    for n, o in enumerate(objects, start=1):
        cx, cy = o['center']
        cv2.drawContours(out, [o['contour']], -1, (0, 255, 0), 2)
        cv2.circle(out, (cx, cy), 4, (0, 0, 255), -1)
        text = f'{n}: ' + (f'{o["distance"]:.0f} mm' if o['distance'] else '---')
        cv2.putText(out, text, (cx - 40, cy - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(out, text, (cx - 40, cy - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)


def main():
    rclpy.init()
    node = ImageListener()
    if TUNING:
        create_tuning_window()
    last_print = 0.0

    try:
        while True:
            rclpy.spin_once(node)
            depth_image = node.depth_image
            color_image = node.color_image
            if depth_image is None or color_image is None:
                continue

            lower, upper, min_area = read_tuning()
            objects, mask = detect(color_image, depth_image, lower, upper, min_area)

            out = color_image.copy()
            draw_objects(out, objects)
            if USE_HOUGH:
                draw_hough_circles(color_image, mask, out)

            mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            images = np.hstack((out, mask_bgr))
            cv2.namedWindow('yellow_detect', cv2.WINDOW_AUTOSIZE)
            cv2.imshow('yellow_detect', images)
            cv2.waitKey(1)

            now = node.get_clock().now().nanoseconds / 1e9
            if now - last_print >= 1.0:
                last_print = now
                dists = [f'{o["distance"]:.0f}' if o['distance'] else '---' for o in objects]
                node.get_logger().info(
                    f'{len(objects)}個  距離[mm] {dists}  '
                    f'H {lower[0]}-{upper[0]} S {lower[1]}-{upper[1]} '
                    f'V {lower[2]}-{upper[2]} area {min_area}')

    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
