"""YOLO + ByteTrack on the wrist camera.

Publishes:
  /vision/target        vision_msgs/Detection2D       locked target (id = ByteTrack id)
  /vision/detections    vision_msgs/Detection2DArray  all tracked objects
  /vision/debug_image   sensor_msgs/Image             annotated frame
Service:
  ~/reset_lock          std_srvs/Trigger              drop the current target
"""
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from arm_vision.target_selector import TargetSelector, Track


class YoloTrackerNode(Node):
    def __init__(self):
        super().__init__("yolo_tracker")
        p = self.declare_parameter
        p("image_topic", "/camera/image_raw")
        p("model", "yolov8n.pt")
        p("device", "cpu")
        p("imgsz", 640)
        p("conf", 0.4)
        p("iou", 0.5)
        p("tracker", "bytetrack.yaml")
        p("target_classes", [""])
        p("lost_timeout", 1.0)
        p("publish_debug_image", True)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731

        from ultralytics import YOLO  # heavy import, keep it local

        self.model = YOLO(gp("model"))
        names = self.model.names  # {id: name}
        wanted = [c for c in gp("target_classes") if c]
        unknown = [c for c in wanted if c not in names.values()]
        if unknown:
            self.get_logger().warn(f"Classes not in model: {unknown}")
        # detect/track everything (so the debug view shows what YOLO sees), lock only on `wanted`
        self.wanted = set(wanted)

        self.bridge = CvBridge()
        self.selector = None
        self.lost_timeout = gp("lost_timeout")
        self.debug = gp("publish_debug_image")

        self.latest = None        # newest image; older ones are dropped (no queueing lag)
        self.n_frames = 0
        self.t_infer = 0.0
        self.t_last_log = self.get_clock().now().nanoseconds * 1e-9

        self.pub_target = self.create_publisher(Detection2D, "/vision/target", 10)
        self.pub_dets = self.create_publisher(Detection2DArray, "/vision/detections", 10)
        self.pub_dbg = self.create_publisher(Image, "/vision/debug_image", 1)
        self.create_subscription(Image, gp("image_topic"), self.on_image, qos_profile_sensor_data)
        self.create_timer(0.005, self.process)
        self.create_service(Trigger, "~/reset_lock", self.on_reset)
        self.get_logger().info(f"YOLO model {gp('model')} ready, classes={wanted or 'all'}")

    def on_reset(self, _req, res):
        if self.selector:
            self.selector.reset()
        res.success = True
        res.message = "target lock cleared"
        return res

    def on_image(self, msg: Image):
        self.latest = msg

    def process(self):
        msg, self.latest = self.latest, None
        if msg is None:
            return
        t0 = time.perf_counter()
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        h, w = frame.shape[:2]
        if self.selector is None:
            self.selector = TargetSelector(w, h, self.lost_timeout)

        res = self.model.track(
            frame, persist=True, tracker=self.get_parameter("tracker").value,
            conf=self.get_parameter("conf").value, iou=self.get_parameter("iou").value,
            imgsz=self.get_parameter("imgsz").value, device=self.get_parameter("device").value,
            verbose=False)[0]

        tracks = []
        boxes = res.boxes
        if boxes is not None and boxes.id is not None:
            for xywh, tid, c, cls in zip(boxes.xywh.tolist(), boxes.id.int().tolist(),
                                         boxes.conf.tolist(), boxes.cls.int().tolist()):
                tracks.append(Track(tid, res.names[cls], c, *xywh))

        now = self.get_clock().now().nanoseconds * 1e-9
        lockable = [t for t in tracks if not self.wanted or t.cls_name in self.wanted]
        target = self.selector.update(lockable, now)

        arr = Detection2DArray(header=msg.header)
        for t in tracks:
            arr.detections.append(self._to_msg(t, msg.header))
        self.pub_dets.publish(arr)
        if target is not None:
            self.pub_target.publish(self._to_msg(target, msg.header))

        if self.debug:
            self._publish_debug(frame, tracks, target, msg.header)

        self.n_frames += 1
        self.t_infer += time.perf_counter() - t0
        if now - self.t_last_log > 3.0:
            fps = self.n_frames / (now - self.t_last_log)
            self.get_logger().info(
                f"{fps:.1f} FPS, {1000 * self.t_infer / max(self.n_frames, 1):.0f} ms/frame, "
                f"{len(tracks)} objects: {sorted({t.cls_name for t in tracks})}, "
                f"target={target.cls_name + '#' + str(target.track_id) if target else None}")
            self.n_frames, self.t_infer, self.t_last_log = 0, 0.0, now

    @staticmethod
    def _to_msg(t: Track, header) -> Detection2D:
        d = Detection2D(header=header)
        d.id = str(t.track_id)
        d.bbox.center.position.x = float(t.cx)
        d.bbox.center.position.y = float(t.cy)
        d.bbox.size_x = float(t.w)
        d.bbox.size_y = float(t.h)
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = t.cls_name
        hyp.hypothesis.score = float(t.conf)
        d.results.append(hyp)
        return d

    def _publish_debug(self, frame, tracks, target, header):
        h, w = frame.shape[:2]
        cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
        for t in tracks:
            locked = target is not None and t.track_id == target.track_id
            lockable = not self.wanted or t.cls_name in self.wanted
            color = (0, 0, 255) if locked else ((0, 255, 0) if lockable else (160, 160, 160))
            p1 = (int(t.cx - t.w / 2), int(t.cy - t.h / 2))
            p2 = (int(t.cx + t.w / 2), int(t.cy + t.h / 2))
            cv2.rectangle(frame, p1, p2, color, 2)
            cv2.putText(frame, f"#{t.track_id} {t.cls_name} {t.conf:.2f}", (p1[0], p1[1] - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            if locked:
                cv2.line(frame, (w // 2, h // 2), (int(t.cx), int(t.cy)), color, 1)
        out = self.bridge.cv2_to_imgmsg(frame, "bgr8")
        out.header = header
        self.pub_dbg.publish(out)


def main():
    rclpy.init()
    node = YoloTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
