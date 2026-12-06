"""Small software 3D renderer for Tk; no OpenGL or scientific stack required.

Draws the CAD assembly from web/arm_model.json (made by CAD/step_to_arm_model.py).
"""

import json
import math
from pathlib import Path


MODEL = json.loads((Path(__file__).parent / "web" / "arm_model.json").read_text())
CENTER = MODEL["center"]
FLOOR_Z = min(v[2] for g in MODEL["groups"] for v in g["vertices"])


def _faces(group, verts):
    return [([verts[i] for i in face], group["color"]) for face in group["faces"]]


STATIC_FACES = [f for g in MODEL["groups"] if not g["moving"] for f in _faces(g, g["vertices"])]


def forearm_mesh(angle):
    """Faces (points, color) of the parts that move with the joint, rotated to the encoder angle."""
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    return [f for g in MODEL["groups"] if g["moving"]
            for f in _faces(g, [(x * c - z * s, y, x * s + z * c) for x, y, z in g["vertices"]])]


class ArmView:
    def __init__(self, canvas):
        self.canvas = canvas
        self.azimuth, self.elevation, self.zoom = 35, 18, 1.0
        self.angle, self.target = 0.0, None
        self.drag = None
        self._drawn = None          # what is on the canvas now, to skip identical redraws
        self._static = (None, [])   # fixed parts projected for one camera: (camera, faces)
        canvas.bind("<ButtonPress-1>", self._press)
        canvas.bind("<B1-Motion>", self._drag)
        canvas.bind("<MouseWheel>", lambda e: self._zoom(1.1 if e.delta > 0 else 0.9))
        canvas.bind("<Button-4>", lambda _: self._zoom(1.1))
        canvas.bind("<Button-5>", lambda _: self._zoom(0.9))
        canvas.bind("<Configure>", lambda _: self.draw())
        canvas.bind("<Double-Button-1>", lambda _: self.reset())

    def _press(self, event):
        self.drag = (event.x, event.y)

    def _drag(self, event):
        if self.drag:
            self.azimuth += (event.x - self.drag[0]) * 0.5
            self.elevation = max(-75, min(75, self.elevation + (event.y - self.drag[1]) * 0.5))
            self.drag = (event.x, event.y)
            self.draw()

    def _zoom(self, factor):
        self.zoom = max(0.5, min(2.5, self.zoom * factor))
        self.draw()

    def reset(self):
        self.azimuth, self.elevation, self.zoom = 35, 18, 1
        self.draw()

    def project(self, point):
        x, y, z = (point[i] - CENTER[i] for i in range(3))
        az, el = math.radians(self.azimuth), math.radians(self.elevation)
        horizontal = x * math.cos(az) - y * math.sin(az)
        away = x * math.sin(az) + y * math.cos(az)
        vertical = z * math.cos(el) - away * math.sin(el)
        depth = away * math.cos(el) + z * math.sin(el)
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        scale = min(w, h) * 0.31 * self.zoom * 5 / (5 - depth)
        return (w / 2 + horizontal * scale, h / 2 - vertical * scale, depth)

    def draw(self, angle=None, target=None):
        if angle is not None:
            self.angle, self.target = angle, target
        canvas = self.canvas
        camera = (self.azimuth, self.elevation, self.zoom, canvas.winfo_width(), canvas.winfo_height())
        if (camera, self.angle, self.target) == self._drawn:
            return  # ~0.1 s per full redraw: don't repeat it on every poll
        self._drawn = (camera, self.angle, self.target)
        canvas.delete("all")
        cx, cy = CENTER[0], CENTER[1]
        for i in range(-4, 5):
            for a, b in (((cx + i * 0.3, cy - 1.2, FLOOR_Z), (cx + i * 0.3, cy + 1.2, FLOOR_Z)),
                         ((cx - 1.2, cy + i * 0.3, FLOOR_Z), (cx + 1.2, cy + i * 0.3, FLOOR_Z))):
                p, q = self.project(a), self.project(b)
                canvas.create_line(*p[:2], *q[:2], fill="#1b3046")
        az, el = math.radians(self.azimuth), math.radians(self.elevation)
        toward = (math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el))  # depth axis
        def prepared(mesh):
            out = []
            for points, color in mesh:
                a, b, c = points
                u = [b[i] - a[i] for i in range(3)]
                v = [c[i] - a[i] for i in range(3)]
                n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
                length = math.sqrt(sum(k * k for k in n)) or 1
                light = abs(sum(n[i] * toward[i] for i in range(3))) / length
                projected = [self.project(point) for point in points]
                out.append((sum(p[2] for p in projected) / 3, projected, color, light))
            return out

        if self._static[0] != camera:
            self._static = (camera, prepared(STATIC_FACES))
        faces = self._static[1] + prepared(forearm_mesh(self.angle))
        for depth, points, color, light in sorted(faces, key=lambda face: face[0]):
            # Light from the viewer: faces turned toward the camera are brightest.
            shade = 0.5 + 0.6 * light
            rgb = [min(255, int(int(color[i:i + 2], 16) * shade)) for i in (1, 3, 5)]
            fill = "#%02x%02x%02x" % tuple(rgb)
            canvas.create_polygon(*[v for p in points for v in p[:2]], fill=fill, outline=fill)
        if self.target is not None:
            r = math.radians(self.target)
            p = self.project((0, 0, 0))
            q = self.project((math.cos(r) * 1.4, 0, math.sin(r) * 1.4))
            canvas.create_line(*p[:2], *q[:2], fill="#f5bb69", width=2, dash=(5, 4))
        canvas.create_text(16, 18, text="LIVE ARM  /  ENCODER ANGLE", fill="#8da5bc", anchor="nw", font=("Segoe UI", 9))
        canvas.create_text(16, canvas.winfo_height() - 22, text="Drag to orbit · Scroll to zoom · Double-click to reset", fill="#8da5bc", anchor="w", font=("Segoe UI", 9))
