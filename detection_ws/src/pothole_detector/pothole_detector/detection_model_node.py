#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
from ultralyticsplus import YOLO
import time
from rclpy.qos import qos_profile_sensor_data


class DetectionModelNode(Node):
    def __init__(self):
        super().__init__('detection_model_node')

        self.bridge = CvBridge()

        self.get_logger().info("Loading YOLO model...")
        self.model = YOLO("keremberke/yolov8n-pothole-segmentation")
        self.model.to("cuda")

        # ====== TUNING KNOBS ======
        self.CONF_MIN = 0.50   # try 0.40 -> 0.50 -> 0.60
        self.IOU_NMS = 0.35    # lower => fewer duplicates
        # =========================

        # Apply to model (still also filter manually below)
        self.model.overrides['conf'] = self.CONF_MIN
        self.model.overrides['iou'] = self.IOU_NMS

        self.get_logger().info(f"YOLO loaded. conf_min={self.CONF_MIN}, iou_nms={self.IOU_NMS}")

        self.last_inference_time = 0.0
        self.inference_period = 1.0  # seconds

        self.subscription = self.create_subscription(
            Image,
            '/zed/custom/image_rect_color',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(
            Float32MultiArray,
            '/pothole_detection/detections',
            10
        )

        self._dbg_counter = 0
        self.get_logger().info("Pothole Detection Node started.")

    def image_callback(self, msg):
        now = time.time()
        if (now - self.last_inference_time) < self.inference_period:
            return
        self.last_inference_time = now

        # Your Node B publishes rgb8. Use rgb8 here to avoid channel confusion.
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')

        results = self.model(frame, verbose=False)[0]

        out = Float32MultiArray()
        kept = 0

        if results.boxes is not None and len(results.boxes) > 0:
            for b in results.boxes:
                conf = float(b.conf[0])
                if conf < self.CONF_MIN:
                    continue

                xmin, ymin, xmax, ymax = b.xyxy[0].tolist()
                out.data.extend([xmin, ymin, xmax, ymax, conf])
                kept += 1

        if kept > 0:
            self.pub.publish(out)

        # Throttle logs
        self._dbg_counter += 1
        if self._dbg_counter % 5 == 0:
            self.get_logger().info(f"Detections kept: {kept}")

def main(args=None):
    rclpy.init(args=args)
    node = DetectionModelNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
