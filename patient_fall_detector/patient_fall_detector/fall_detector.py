import time
import math
import cv2
import numpy as np
import mediapipe as mp
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge


class FallDetector(Node):
    def __init__(self):
        super().__init__('fall_detector')
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, '/camera/image_raw', self.image_cb, 10)

        self.activity_pub = self.create_publisher(String, '/patient_activity', 10)
        self.alert_pub = self.create_publisher(Bool, '/fall_alert', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.img_pub = self.create_publisher(Image, '/perception/annotated_image', 10)

        self.mp_pose = mp.solutions.pose
        self.pose = self.mp_pose.Pose(
            min_detection_confidence=0.5, min_tracking_confidence=0.5
        )
        self.mp_draw = mp.solutions.drawing_utils

        self.prev_hip_y = None
        self.prev_time = time.time()
        self.fall_belief = 0.05

    def preprocess(self, frame):
        lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)
        clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        cl = clahe.apply(l)
        enhanced = cv2.cvtColor(cv2.merge((cl, a, b)), cv2.COLOR_LAB2BGR)
        return cv2.GaussianBlur(enhanced, (3, 3), 0)

    def update_bayes_belief(self, likelihood_fall, confidence):
        prior = 0.92 * self.fall_belief + 0.08 * (1.0 - self.fall_belief) * 0.1
        eff_likelihood = confidence * likelihood_fall + (1.0 - confidence) * 0.5
        num = eff_likelihood * prior
        den = num + (1.0 - eff_likelihood) * (1.0 - prior)
        self.fall_belief = np.clip(num / (den + 1e-6), 0.01, 0.99)
        return self.fall_belief

    def image_cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        proc = self.preprocess(frame)
        rgb = cv2.cvtColor(proc, cv2.COLOR_BGR2RGB)
        results = self.pose.process(rgb)

        now = time.time()
        dt = max(now - self.prev_time, 1e-3)
        self.prev_time = now

        activity = "No Patient"
        h, w, _ = frame.shape

        if results.pose_landmarks:
            lm = results.pose_landmarks.landmark
            self.mp_draw.draw_landmarks(
                frame, results.pose_landmarks, self.mp_pose.POSE_CONNECTIONS
            )

            xs = [p.x * w for p in lm if p.visibility > 0.3]
            ys = [p.y * h for p in lm if p.visibility > 0.3]
            avg_vis = float(np.mean([lm[i].visibility for i in [11, 12, 23, 24]]))

            if len(xs) >= 4:
                x_min, x_max = int(min(xs)), int(max(xs))
                y_min, y_max = int(min(ys)), int(max(ys))
                box_w = max(x_max - x_min, 1)
                box_h = max(y_max - y_min, 1)
                aspect_ratio = box_w / box_h

                sh_x = (lm[11].x + lm[12].x) / 2.0
                sh_y = (lm[11].y + lm[12].y) / 2.0
                hip_x = (lm[23].x + lm[24].x) / 2.0
                hip_y = (lm[23].y + lm[24].y) / 2.0

                torso_angle = abs(math.degrees(math.atan2(hip_x - sh_x, hip_y - sh_y + 1e-6)))
                if torso_angle > 90:
                    torso_angle = 180 - torso_angle

                vy = (hip_y - self.prev_hip_y) / dt if self.prev_hip_y is not None else 0.0
                self.prev_hip_y = hip_y

                if aspect_ratio > 1.15 or torso_angle > 55.0:
                    activity = "Fallen / Lying"
                    likelihood_fall = 0.88 if vy > 0.25 else 0.78
                elif torso_angle > 28.0:
                    activity = "Bending"
                    likelihood_fall = 0.35
                elif hip_y > 0.62:
                    activity = "Sitting"
                    likelihood_fall = 0.15
                else:
                    activity = "Standing"
                    likelihood_fall = 0.05

                prob = self.update_bayes_belief(likelihood_fall, avg_vis)
                fall_detected = prob > 0.75

                color = (0, 0, 255) if fall_detected else (0, 255, 0)
                cv2.rectangle(frame, (x_min, y_min), (x_max, y_max), color, 2)
                cv2.putText(frame, f"Activity: {activity}", (15, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
                cv2.putText(frame, f"Fall Prob: {prob:.2f} | Vis: {avg_vis:.2f}", (15, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)

                if fall_detected:
                    cv2.putText(frame, "FALL ALERT!", (15, 95),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)
                    self.cmd_pub.publish(Twist())

                self.alert_pub.publish(Bool(data=bool(fall_detected)))
        else:
            self.update_bayes_belief(0.5, 0.0)
            self.alert_pub.publish(Bool(data=False))

        self.activity_pub.publish(String(data=activity))
        self.img_pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))


def main(args=None):
    rclpy.init(args=args)
    node = FallDetector()
    rclpy.spin(node)
    rclpy.shutdown()
