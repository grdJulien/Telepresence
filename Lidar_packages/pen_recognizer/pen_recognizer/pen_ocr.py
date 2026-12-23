"""
Node OCR : s'abonne a /pen_position, decoupe en traits, et a chaque fin de
caractere (pause) rasterise le trace puis le reconnait avec Tesseract.

Publie le resultat sur /pen_text (std_msgs/String).
Affiche l'image envoyee a Tesseract (fenetre 'ocr_input') pour debug.

Touches : c = effacer l'image affichee, q = quitter
"""

import time

import cv2
import numpy as np
import pytesseract
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import String

CANVAS = 200      # taille de l'image envoyee a Tesseract (px)
CHAR_SIZE = 120   # taille max du caractere dans l'image (px)
THICKNESS = 5    # epaisseur du trait (px)


class PenOcr(Node):
    def __init__(self):
        super().__init__('pen_ocr')

        self.stroke_gap_s = self.declare_parameter('stroke_gap_s', 0.4).value
        self.char_gap_s = self.declare_parameter('char_gap_s', 1.0).value
        self.max_jump_m = self.declare_parameter('max_jump_m', 0.10).value
        self.min_points = self.declare_parameter('min_points', 3).value
        self.whitelist = self.declare_parameter('whitelist', '0123456789abcdefghijklmnopqrstuvxyzABCDEFGHIJKLMNOPQRSTUVWXYZ').value

        self.strokes = []
        self.last_t = None
        self.last_img = np.full((CANVAS, CANVAS), 255, np.uint8)

        self.pub = self.create_publisher(String, 'pen_text', 10)
        self.create_subscription(PointStamped, 'pen_position', self.on_point, 10)
        self.create_timer(0.05, self.tick)

    # ---- RECEPTION (meme logique de decoupe que pen_viewer) ----
    def on_point(self, msg):
        now = time.monotonic()
        p = (msg.point.x, msg.point.y)

        new_stroke = (
            not self.strokes
            or self.last_t is None
            or now - self.last_t > self.stroke_gap_s
        )
        if not new_stroke:
            lx, ly = self.strokes[-1][-1]
            if np.hypot(p[0] - lx, p[1] - ly) > self.max_jump_m:
                new_stroke = True

        if new_stroke:
            self.strokes.append([p])
        else:
            self.strokes[-1].append(p)
        self.last_t = now

    # ---- RASTERISATION ----
    def rasterize(self):
        all_pts = np.array([p for s in self.strokes for p in s], dtype=np.float32)
        mn = all_pts.min(axis=0)
        mx = all_pts.max(axis=0)
        size = max(mx[0] - mn[0], mx[1] - mn[1], 1e-6)
        scale = CHAR_SIZE / size
        center = (mn + mx) / 2.0

        def to_px(p):
            x = (p[0] - center[0]) * scale + CANVAS / 2
            y = (p[1] - center[1]) * scale + CANVAS / 2
            return int(round(x)), int(round(y))

        img = np.full((CANVAS, CANVAS), 255, np.uint8)   # fond blanc
        for stroke in self.strokes:
            pts = [to_px(p) for p in stroke]
            if len(pts) == 1:
                cv2.circle(img, pts[0], THICKNESS // 2, 0, -1)
            else:
                cv2.polylines(img, [np.array(pts, np.int32)], False, 0, THICKNESS)

        # Adoucit les angles pour ressembler a de l'ecriture
        return cv2.GaussianBlur(img, (5, 5), 0)

    # ---- RECONNAISSANCE ----
    def recognize(self, img):
        config = f'--psm 8 --oem 3 -c tessedit_char_whitelist={self.whitelist}'
        text = pytesseract.image_to_string(img, lang='eng', config=config).strip()
        return text

    # ---- BOUCLE ----
    def tick(self):
        if (self.strokes and self.last_t is not None
                and time.monotonic() - self.last_t > self.char_gap_s):
            n_pts = sum(len(s) for s in self.strokes)
            if n_pts >= self.min_points:
                img = self.rasterize()
                self.last_img = img
                text = self.recognize(img)
                self.get_logger().info(
                    f'{n_pts} points, {len(self.strokes)} trait(s) -> "{text}"')
                self.pub.publish(String(data=text))
            else:
                self.get_logger().info(f'Ignore : {n_pts} point(s) seulement')
            self.strokes.clear()
            self.last_t = None

        cv2.imshow('ocr_input', self.last_img)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('c'):
            self.last_img = np.full((CANVAS, CANVAS), 255, np.uint8)
        elif key == ord('q'):
            rclpy.shutdown()


def main():
    rclpy.init()
    node = PenOcr()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
