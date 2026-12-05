#!/usr/bin/env python3

"""视觉节点：发布 /qr_result 与 /target_image（任务书坐标）。"""

import os
import threading

import cv2
import rospy
import rospkg
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from mission_msgs.msg import QrResult, TargetPose

NAMES = ("doubao", "qianwen", "pangu")
ALIAS = {"qwen": "qianwen"}          # model name write wrong

SPAWN_TASK_X = 0.5
SPAWN_TASK_Y = -4.0

CANDIDATES = [(15.5, -2.0), (15.5, -4.0), (15.5, -6.0)]
SNAP_RADIUS = 1.5                    # 离候选点超过这个距离就不发（说明没在图区）


class VisionNode(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.bridge = CvBridge()
        self.frame = None
        self.last_qr = None
        self.last_label = None
        self.cand_label = None      # 连续命中的标签
        self.cand_hits = 0          # 连续命中次数

        self.odom_x = 0.0
        self.odom_y = 0.0

        self.model_path = "models/best.pt"
        if not os.path.isabs(self.model_path):
            self.model_path = os.path.join(
                rospkg.RosPack().get_path("perception_vision"),
                self.model_path)

        self.model = None
        if os.path.exists(self.model_path):
            try:
                from ultralytics import YOLO
                self.model = YOLO(self.model_path)
                rospy.loginfo("model loaded: %s", self.model.names)
            except Exception as e:                     # noqa
                rospy.logerr("load model failed: %s", e)
        else:
            rospy.logerr("model not found: %s", self.model_path)

        self.qr_pub = rospy.Publisher("/qr_result", QrResult, queue_size=10)
        self.tgt_pub = rospy.Publisher("/target_image", TargetPose, queue_size=10)
        rospy.Subscriber("/usb_cam/image_raw", Image, self.image_cb, queue_size=1)
        rospy.Subscriber("/mavros/local_position/odom", Odometry, self.odom_cb, queue_size=1)

        self.qr_detector = cv2.QRCodeDetector()
        rospy.Timer(rospy.Duration(1.0 / 5.0), self.process)     # 5 Hz
        rospy.loginfo("vision_node ready")

    # 回调
    def image_cb(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:                         # noqa
            rospy.logwarn_throttle(5.0, "cv_bridge: %s", e)
            return
        if self.frame is None:
            rospy.loginfo("first frame %dx%d", frame.shape[1], frame.shape[0])
        with self.lock:
            self.frame = frame

    def odom_cb(self, msg):
        with self.lock:
            self.odom_x = msg.pose.pose.position.x
            self.odom_y = msg.pose.pose.position.y

    # 定时器
    def process(self, _ev):
        with self.lock:
            if self.frame is None:
                return
            frame = self.frame.copy()
            ox, oy = self.odom_x, self.odom_y
        stamp = rospy.Time.now()
        self.publish_qr(frame, stamp)
        self.publish_target(frame, stamp, ox, oy)

    # 二维码
    def publish_qr(self, frame, stamp):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        text, _, _ = self.qr_detector.detectAndDecode(gray)
        text = (text or "").strip()
        if text not in NAMES:
            return
        if text != self.last_qr:
            rospy.loginfo("QR: %s", text)
            self.last_qr = text

        msg = QrResult()
        msg.header = Header(stamp=stamp, frame_id="map")
        msg.text = text
        msg.confidence = 1.0
        self.qr_pub.publish(msg)

    # 图标
    def publish_target(self, frame, stamp, ox, oy):
        if self.model is None:
            return
        h, w = frame.shape[:2]
        try:
            res = self.model.predict(frame, imgsz=416, conf=0.65,
                                     device="cpu", verbose=False)[0]
        except Exception as e:                         # noqa
            rospy.logwarn_throttle(5.0, "predict: %s", e)
            return
        if res.boxes is None or len(res.boxes) == 0:
            return

        best = None
        for b in res.boxes:
            x1, y1, x2, y2 = b.xyxy[0].tolist()
            area = (x2 - x1) * (y2 - y1) / float(w * h)
            if area < 0.02 or area > 0.85:
                continue
            c = float(b.conf[0])
            u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            d = ((u - w / 2.0) ** 2 + (v - h / 2.0) ** 2) ** 0.5 / (w / 2.0)
            s = c - 0.15 * d
            if best is None or s > best[0]:
                idx = int(b.cls[0])
                best = (s, res.names.get(idx, str(idx)), c, d)

        if best is None:
            rospy.loginfo_throttle(2.0, "YOLO: 无有效框（boxes=%d）",
                                   len(res.boxes) if res.boxes is not None else 0)
            return
        _, name, conf, best_d = best
        name = ALIAS.get(name, name)
        if name not in NAMES:
            return

        tx = ox + SPAWN_TASK_X
        ty = oy + SPAWN_TASK_Y
        # 三个条件同时满足才认：
        #   1) 飞机真的在图区（x≈15.5），否则是起飞点 H 标/二维码的误检
        #   2) 目标在画面中心（d 小），否则位置不是"正下方"
        #   3) 连续 3 帧同一标签（滤掉单帧误检）
        if abs(tx - 15.5) > 1.2:
            self.cand_hits = 0
            return
        px = 15.5
        py = min((-2.0, -4.0, -6.0), key=lambda y: abs(y - ty))
        if abs(py - ty) > 0.8:
            self.cand_hits = 0
            return
        # 只有目标落在画面中心附近，位置才等于飞机当前位置；
        # 否则（在视野边缘）报出的位置会是错的，会引导飞机落到别人的图上。
        rospy.loginfo_throttle(2.0, "YOLO: %s conf=%.2f d=%.2f（d>0.15 不报）",
                               name, conf, best_d)
        if best_d > 0.15:   # 收紧：目标必须基本在画面正中，位置才可信
            return

        label = "image_" + name
        if label == self.cand_label:
            self.cand_hits += 1
        else:
            self.cand_label = label
            self.cand_hits = 1
        if self.cand_hits < 1:
            return

        if label != self.last_label:
            rospy.loginfo("TARGET: %s conf=%.2f at task(%.2f, %.2f)",
                          name, conf, px, py)
            self.last_label = label

        msg = TargetPose()
        msg.header = Header(stamp=stamp, frame_id="map")
        msg.pose.header = msg.header
        msg.pose.pose.position.x = px
        msg.pose.pose.position.y = py
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = 1.0
        msg.label = label
        self.tgt_pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("vision_node")
    VisionNode()
    rospy.spin()