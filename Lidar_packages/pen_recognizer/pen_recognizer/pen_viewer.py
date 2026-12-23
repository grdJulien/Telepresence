"""
Etape 1-2-4 : s'abonne a /pen_position, decoupe en traits, trace en temps reel.

Touches (fenetre OpenCV) :
  c : effacer le trace
  q : quitter
"""

import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node

WIN = 800


class PenViewer(Node):
    def __init__(self):
        super().__init__('pen_viewer')

        # Meme zone que le node lidar (en metres)
        self.x_min = self.declare_parameter('view_x_min', -0.85).value
        self.x_max = self.declare_parameter('view_x_max', 0.665).value
        self.y_min = self.declare_parameter('view_y_min', 0.10).value
        self.y_max = self.declare_parameter('view_y_max', 1.00).value

        # Stylo leve (nouveau trait) / caractere termine
        self.stroke_gap_s = self.declare_parameter('stroke_gap_s', 0.4).value
        self.char_gap_s = self.declare_parameter('char_gap_s', 1.0).value
        # Saut max entre 2 points d'un meme trait (m)
        self.max_jump_m = self.declare_parameter('max_jump_m', 0.10).value

        self.strokes = []          # liste de traits, chaque trait = liste de (x, y)
        self.last_t = None         # heure de reception du dernier point
        self.char_done = True      # evite d'afficher "termine" en boucle

        self.create_subscription(PointStamped, 'pen_position', self.on_point, 10)
        self.create_timer(0.03, self.draw)

    # ---- RECEPTION ----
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
                new_stroke = True   # saut aberrant : on coupe le trait

        if new_stroke:
            self.strokes.append([p])
        else:
            self.strokes[-1].append(p)

        self.last_t = now
        self.char_done = False

    # ---- CONVERSION ----
    def to_px(self, p):
        px = int((p[0] - self.x_min) / (self.x_max - self.x_min) * WIN)
        py = int((p[1] - self.y_min) / (self.y_max - self.y_min) * WIN)
        return px, py

    # ---- AFFICHAGE ----
    def draw(self):
        # Fin de caractere : pause longue apres le dernier point
        if (self.last_t is not None and not self.char_done
                and time.monotonic() - self.last_t > self.char_gap_s):
            self.char_done = True
            n_pts = sum(len(s) for s in self.strokes)
            self.get_logger().info(
                f'Caractere termine : {len(self.strokes)} trait(s), {n_pts} points')
            # TODO etape 3-5 : nettoyer, rasteriser, reconnaitre

        img = np.full((WIN, WIN, 3), (20, 15, 15), np.uint8)

        for i, stroke in enumerate(self.strokes):
            is_last = (i == len(self.strokes) - 1) and not self.char_done
            color = (255, 120, 0) if is_last else (255, 255, 255)   # BGR
            pts = [self.to_px(p) for p in stroke]
            if len(pts) > 1:
                cv2.polylines(img, [np.array(pts, np.int32)], False, color, 2)
            for pt in pts:
                cv2.circle(img, pt, 3, color, -1)

        cv2.imshow('pen_viewer', img)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('c'):
            self.strokes.clear()
            self.last_t = None
            self.char_done = True
        elif key == ord('q'):
            rclpy.shutdown()


def main():
    rclpy.init()
    node = PenViewer()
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
