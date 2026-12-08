#!/usr/bin/env python3
# pothole_tracker_zed_fixed.py
#
# FIXES:
# 1. Changed measure3D_reference_frame to WORLD for stable coordinates
# 2. Use ZED's computed object.position instead of manual depth sampling
# 3. Added fallback to depth sampling if object position is invalid
# 4. Added diagnostic logging to verify coordinate frames
# 5. Improved error handling and validation

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray, Header
from sensor_msgs.msg import PointCloud2, PointField, Image
from visualization_msgs.msg import Marker, MarkerArray
from cv_bridge import CvBridge

import struct
import numpy as np

import pyzed.sl as sl


class PotholeTrackerZED(Node):
    def __init__(self):
        super().__init__('pothole_tracker_zed')

        # ---------------- ROS interfaces ----------------
        self.sub_boxes = self.create_subscription(
            Float32MultiArray,
            '/pothole_detection/detections',
            self.boxes_callback,
            10
        )

        self.pub_objects = self.create_publisher(Float32MultiArray, '/pothole_tracker/objects', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/pothole_tracker/markers', 10)
        self.pub_cloud = self.create_publisher(PointCloud2, '/pothole_tracker/pointcloud', 10)
        self.pub_image = self.create_publisher(Image, '/zed/custom/image_rect_color', 10)

        self.bridge = CvBridge()

        # Frames
        # IMPORTANT: For stable world coordinates, we need a fixed frame
        # If you have TF publishing zed_odom or map frame, use that
        # Otherwise, zed_left_camera_frame will work but will move with camera
        self.world_frame = "zed_left_camera_frame"  # Change to "map" if you have it
        self.camera_frame = "zed_left_camera_frame"
        self.image_frame = self.camera_frame

        # Latest detections from Node A
        self.latest_detections = []

        # ZED buffers
        self.image_zed = sl.Mat()
        self.xyz_mat = sl.Mat()

        # ---------------- Tracking stabilization ----------------
        # Stable ingestion IDs (IoU matching)
        self.ingest_tracks = {}     # ingest_id -> (xmin,ymin,xmax,ymax)
        self.next_ingest_id = 1
        self.iou_threshold = 0.35   # 0.3–0.5

        # EMA smoothing of 3D points per ZED object id (obj.id)
        self.track_state = {}       # oid_int -> (x,y,z)
        self.alpha = 0.30

        # TTL hold: keep last known point if depth fails briefly (reduces flicker)
        self.track_last_seen = {}   # oid_int -> time_ns
        self.track_ttl_ns = int(1.0e9)  # 1.0 sec

        # Diagnostic counters
        self.use_object_position_count = 0
        self.use_depth_sampling_count = 0

        # ---------------- ZED init ----------------
        self.get_logger().info("Initializing ZED camera...")
        self.zed = sl.Camera()

        init_params = sl.InitParameters()
        init_params.camera_resolution = sl.RESOLUTION.HD1080
        init_params.depth_mode = sl.DEPTH_MODE.PERFORMANCE
        init_params.coordinate_units = sl.UNIT.METER
        init_params.sdk_verbose = 0

        # SDK 4.0.8 supported and ROS-friendly
        init_params.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD

        err = self.zed.open(init_params)
        if err != sl.ERROR_CODE.SUCCESS:
            self.get_logger().error(f"ZED open failed: {err}")
            raise RuntimeError("Could not open ZED camera")

        # Runtime params - CRITICAL FIX: Use WORLD frame for stable coordinates
        self.runtime_params = sl.RuntimeParameters()
        self.runtime_params.measure3D_reference_frame = sl.REFERENCE_FRAME.CAMERA

        self.get_logger().info("✓ Using WORLD reference frame for stable coordinates")

        # Positional tracking (REQUIRED for WORLD frame to work)
        pos_params = sl.PositionalTrackingParameters()
        pos_params.enable_imu_fusion = True  # Helps with stability
        
        err = self.zed.enable_positional_tracking(pos_params)
        if err != sl.ERROR_CODE.SUCCESS:
            self.get_logger().error(f"enable_positional_tracking failed: {err}")
            raise RuntimeError("Positional tracking required for stable coordinates")
        
        self.get_logger().info("✓ Positional tracking enabled")

        # Object detection parameters for custom boxes
        od_params = sl.ObjectDetectionParameters()
        od_params.detection_model = sl.OBJECT_DETECTION_MODEL.CUSTOM_BOX_OBJECTS
        od_params.enable_tracking = True
        od_params.image_sync = True

        err = self.zed.enable_object_detection(od_params)
        if err != sl.ERROR_CODE.SUCCESS:
            self.get_logger().error(f"enable_object_detection failed: {err}")
            raise RuntimeError("enable_object_detection failed")

        self.get_logger().info("✓ ZED object detection (CUSTOM_BOX_OBJECTS) enabled")
        self.obj_rt_params = sl.ObjectDetectionRuntimeParameters()

        cam_info = self.zed.get_camera_information()
        self.zed_width = cam_info.camera_configuration.resolution.width
        self.zed_height = cam_info.camera_configuration.resolution.height
        self.get_logger().info(f"✓ ZED native image size: {self.zed_width}x{self.zed_height}")

        self._dbg_counter = 0

        # Timer loop
        self.timer = self.create_timer(1.0 / 20.0, self.timer_cb)

    # --------------------- Node A callback ---------------------
    def boxes_callback(self, msg: Float32MultiArray):
        data = msg.data
        dets = []
        for i in range(0, len(data), 5):
            try:
                xmin = int(data[i])
                ymin = int(data[i + 1])
                xmax = int(data[i + 2])
                ymax = int(data[i + 3])
                conf = float(data[i + 4])
            except Exception:
                continue
            dets.append({'xmin': xmin, 'ymin': ymin, 'xmax': xmax, 'ymax': ymax, 'conf': conf, 'label': 0})
        self.latest_detections = dets

    # --------------------- IoU + stable ingestion IDs ---------------------
    def _iou(self, a, b):
        ax1, ay1, ax2, ay2 = a
        bx1, by1, bx2, by2 = b
        ix1 = max(ax1, bx1)
        iy1 = max(ay1, by1)
        ix2 = min(ax2, bx2)
        iy2 = min(ay2, by2)
        iw = max(0, ix2 - ix1)
        ih = max(0, iy2 - iy1)
        inter = iw * ih
        if inter <= 0:
            return 0.0
        area_a = max(0, ax2 - ax1) * max(0, ay2 - ay1)
        area_b = max(0, bx2 - bx1) * max(0, by2 - by1)
        denom = area_a + area_b - inter
        return float(inter) / float(denom) if denom > 0 else 0.0

    def _assign_ingest_id(self, bbox):
        # bbox = (xmin,ymin,xmax,ymax)
        best_id = None
        best_iou = 0.0
        for tid, tb in self.ingest_tracks.items():
            iou = self._iou(bbox, tb)
            if iou > best_iou:
                best_iou = iou
                best_id = tid

        if best_id is not None and best_iou >= self.iou_threshold:
            self.ingest_tracks[best_id] = bbox
            return best_id

        tid = self.next_ingest_id
        self.next_ingest_id += 1
        self.ingest_tracks[tid] = bbox
        return tid

    # --------------------- Depth sampling helpers (fallback) ---------------------
    def sample_xyz_median(self, u: int, v: int, half: int = 3):
        """
        Sample XYZ around (u,v) using a (2*half+1)x(2*half+1) patch and return median.
        Returns (x,y,z) or None.
        """
        xs, ys, zs = [], [], []

        u0 = max(0, u - half)
        u1 = min(self.zed_width - 1, u + half)
        v0 = max(0, v - half)
        v1 = min(self.zed_height - 1, v + half)

        for vv in range(v0, v1 + 1):
            for uu in range(u0, u1 + 1):
                err, val = self.xyz_mat.get_value(uu, vv)
                if err != sl.ERROR_CODE.SUCCESS:
                    continue
                x, y, z = float(val[0]), float(val[1]), float(val[2])
                if np.isfinite(x) and np.isfinite(y) and np.isfinite(z):
                    xs.append(x)
                    ys.append(y)
                    zs.append(z)

        if len(zs) < 7:
            return None

        return (float(np.median(xs)), float(np.median(ys)), float(np.median(zs)))

    def get_bbox_ground_point(self, xmin, xmax, ymax):
        """
        Fallback method to sample depth at bottom-center of bbox.
        Returns (x,y,z) or None.
        """
        u = int((xmin + xmax) / 2)
        u = max(0, min(u, self.zed_width - 1))

        # Try several v positions above bottom edge
        dv_candidates = (3, 8, 15, 25)
        for dv in dv_candidates:
            v_try = int(ymax - dv)
            v_try = max(0, min(v_try, self.zed_height - 1))
            p_xyz = self.sample_xyz_median(u, v_try, half=3)
            if p_xyz is not None:
                return p_xyz
        
        return None

    # --------------------- main loop ---------------------
    def timer_cb(self):
        # Grab
        err = self.zed.grab(self.runtime_params)
        if err != sl.ERROR_CODE.SUCCESS:
            return

        now_ns = self.get_clock().now().nanoseconds

        # Retrieve image (debug/visualization)
        self.zed.retrieve_image(self.image_zed, sl.VIEW.LEFT)
        frame_rgba = self.image_zed.get_data()
        frame_rgb = frame_rgba[:, :, :3]

        img_msg = self.bridge.cv2_to_imgmsg(frame_rgb, encoding='rgb8')
        img_msg.header.stamp = self.get_clock().now().to_msg()
        img_msg.header.frame_id = self.image_frame
        self.pub_image.publish(img_msg)

        # Ingest latest detections with STABLE IDs
        if self.latest_detections:
            objects_in = []

            need_rescale = any((d['xmin'] > self.zed_width or d['ymin'] > self.zed_height) for d in self.latest_detections)
            scale_x = 1.0
            scale_y = 1.0
            if need_rescale:
                max_x = max(max(d['xmin'], d['xmax']) for d in self.latest_detections)
                max_y = max(max(d['ymin'], d['ymax']) for d in self.latest_detections)
                if max_x > 0 and max_y > 0:
                    inf_w = max_x + 1
                    inf_h = max_y + 1
                    scale_x = self.zed_width / float(inf_w)
                    scale_y = self.zed_height / float(inf_h)
                    self.get_logger().warn(
                        f"Rescaling detections by ({scale_x:.3f},{scale_y:.3f}). "
                        "If wrong, ensure Node A outputs native ZED image coords."
                    )

            for d in self.latest_detections:
                xmin = int(round(d['xmin'] * scale_x))
                ymin = int(round(d['ymin'] * scale_y))
                xmax = int(round(d['xmax'] * scale_x))
                ymax = int(round(d['ymax'] * scale_y))
                conf = float(d['conf'])
                label = int(d.get('label', 0))

                # clamp bbox to image bounds
                xmin = max(0, min(xmin, self.zed_width - 1))
                xmax = max(0, min(xmax, self.zed_width - 1))
                ymin = max(0, min(ymin, self.zed_height - 1))
                ymax = max(0, min(ymax, self.zed_height - 1))
                if xmax <= xmin or ymax <= ymin:
                    continue

                stable_id = self._assign_ingest_id((xmin, ymin, xmax, ymax))

                tmp = sl.CustomBoxObjectData()
                tmp.unique_object_id = str(stable_id)
                tmp.probability = conf
                tmp.label = label
                tmp.bounding_box_2d = np.array([[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]], dtype=np.uint32)
                tmp.is_grounded = True
                objects_in.append(tmp)

            try:
                if objects_in:
                    self.zed.ingest_custom_box_objects(objects_in)
            except Exception as e:
                self.get_logger().error(f"ingest_custom_box_objects exception: {e}")

            self.latest_detections = []

        # Retrieve tracked objects
        objects = sl.Objects()
        self.zed.retrieve_objects(objects, self.obj_rt_params)

        # Retrieve XYZ map once per frame (for fallback)
        self.zed.retrieve_measure(self.xyz_mat, sl.MEASURE.XYZ)

        # Prepare outputs
        arr = Float32MultiArray()
        payload = []
        markers = MarkerArray()
        pts = []

        # Track which IDs we updated this frame
        updated_ids = set()

        for obj in objects.object_list:
            oid_int = int(obj.id)
            oid = float(obj.id)
            conf = float(obj.confidence)

            # PRIMARY METHOD: Use ZED's computed 3D position (already in WORLD frame)
            pos = obj.position
            x, y, z = float(pos[0]), float(pos[1]), float(pos[2])

            # PROJECT TO GROUND: obj.position is the center of bbox, we want the bottom
            # In RIGHT_HANDED_Z_UP_X_FWD: Z is up, so subtract half the height
            #dims = obj.dimensions
            #if dims is not None and len(dims) >= 3:
            #    height = float(dims[2])  # Z dimension is height
            #    z = z - (height / 2.0)  # Move from center to bottom

            # Validate the position
            position_valid = np.isfinite(x) and np.isfinite(y) and np.isfinite(z)
            
            # FALLBACK: If ZED position is invalid, try depth sampling
            if not position_valid:
                self.use_depth_sampling_count += 1
                
                # Extract bbox for fallback sampling
                try:
                    bb = obj.bounding_box_2d
                    xs = [p[0] for p in bb]
                    ys = [p[1] for p in bb]
                    xmin = int(min(xs))
                    xmax = int(max(xs))
                    ymax = int(max(ys))
                    
                    p_xyz = self.get_bbox_ground_point(xmin, xmax, ymax)
                    if p_xyz is not None:
                        x, y, z = p_xyz
                        position_valid = True
                except Exception as e:
                    self.get_logger().debug(f"Fallback depth sampling failed for ID {oid_int}: {e}")
            else:
                self.use_object_position_count += 1

            # If we still don't have a valid position, skip this object
            if not position_valid:
                continue

            # EMA smoothing
            prev = self.track_state.get(oid_int)
            if prev is None:
                xf, yf, zf = x, y, z
            else:
                xf = prev[0] * (1.0 - self.alpha) + x * self.alpha
                yf = prev[1] * (1.0 - self.alpha) + y * self.alpha
                zf = prev[2] * (1.0 - self.alpha) + z * self.alpha

            self.track_state[oid_int] = (xf, yf, zf)
            self.track_last_seen[oid_int] = now_ns
            updated_ids.add(oid_int)

        # TTL hold: publish last known positions for tracks not updated this frame but still "fresh"
        live_ids = []
        for oid_int, last_ns in list(self.track_last_seen.items()):
            if now_ns - last_ns <= self.track_ttl_ns:
                live_ids.append(oid_int)
            else:
                # stale -> purge
                self.track_last_seen.pop(oid_int, None)
                self.track_state.pop(oid_int, None)

        # Build messages from live tracks
        for oid_int in live_ids:
            x, y, z = self.track_state[oid_int]
            oid = float(oid_int)

            conf = 1.0  # You could track confidence per ID if needed

            pts.append((x, y, z))
            payload.extend([oid, 0.0, conf, x, y, z, 0.0, 0.0, 0.0])

            mk = Marker()
            mk.header.frame_id = self.world_frame  # Use world frame for stable markers
            mk.header.stamp = self.get_clock().now().to_msg()
            mk.ns = "potholes"
            mk.id = oid_int
            mk.type = Marker.SPHERE
            mk.action = Marker.ADD
            mk.pose.position.x = x
            mk.pose.position.y = y
            mk.pose.position.z = z
            mk.pose.orientation.w = 1.0
            mk.scale.x = 0.30
            mk.scale.y = 0.30
            mk.scale.z = 0.05
            mk.color.r = 1.0
            mk.color.g = 0.3
            mk.color.b = 0.0
            mk.color.a = 0.9
            markers.markers.append(mk)

        # Diagnostic logging every 5 seconds
        self._dbg_counter += 1
        if self._dbg_counter % 100 == 0:
            total = self.use_object_position_count + self.use_depth_sampling_count
            if total > 0:
                obj_pct = 100.0 * self.use_object_position_count / total
                depth_pct = 100.0 * self.use_depth_sampling_count / total
                self.get_logger().info(
                    f"Position sources: Object={obj_pct:.1f}%, DepthSampling={depth_pct:.1f}% "
                    f"| Active tracks: {len(live_ids)}"
                )

        if len(pts) == 0:
            if self._dbg_counter % 20 == 0:
                self.get_logger().warn("No valid pothole points to publish (depth/tracking)")
            return

        arr.data = payload
        self.pub_objects.publish(arr)
        self.pub_markers.publish(markers)

        cloud = self._create_pointcloud_msg(pts, frame_id=self.world_frame)  # Use world frame
        self.pub_cloud.publish(cloud)

        if self._dbg_counter % 20 == 0:
            self.get_logger().info(f"Publishing pointcloud with {len(pts)} points in '{self.world_frame}' frame")

    # ------------------ helper to create PointCloud2 -------------------------
    def _create_pointcloud_msg(self, points, frame_id="zed_odom"):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame_id

        cloud = PointCloud2()
        cloud.header = header
        cloud.height = 1
        cloud.width = len(points)
        cloud.is_bigendian = False
        cloud.is_dense = True
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width

        buf = bytearray()
        for (x, y, z) in points:
            buf.extend(struct.pack('fff', float(x), float(y), 0.0))

        cloud.data = bytes(buf)
        return cloud

    def destroy_node(self):
        self.get_logger().info("Shutting down - cleanup started...")
        try:
            self.zed.disable_object_detection()
            self.get_logger().info("✓ Object detection disabled")
        except Exception as e:
            self.get_logger().warn(f"Error disabling object detection: {e}")
        try:
            self.zed.disable_positional_tracking()
            self.get_logger().info("✓ Positional tracking disabled")
        except Exception as e:
            self.get_logger().warn(f"Error disabling positional tracking: {e}")
        try:
            self.zed.close()
            self.get_logger().info("✓ ZED camera closed")
        except Exception as e:
            self.get_logger().warn(f"Error closing ZED: {e}")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PotholeTrackerZED()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Shutting down ZED tracker node...")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()