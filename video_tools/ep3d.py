"""3D view of the real RoboMaster EP (DJI meshes from robomaster_description) for the Phase 4 video.
Adapted from Phase 3 (video_tools/ep3d.py there): same URDF, same saved arm pose, same look.

Phase 4 scene: the floor of the trial frame, the 1.20 m path with START/END marks, the VERTICAL tag beside the path at
camera height, the robot moved to the EKF pose every frame, the EKF and odometry paths, the 2-sigma ellipse and the
camera->tag ray of each bearing fix, all projected with the same camera so they stay on the floor.

Needs (video only, not the robot): pyrender, trimesh, yourdfpy, pycollada, PyOpenGL with EGL, and the meshes of
robomaster_description (the driver's source package). Found in this order: $ROBOMASTER_DESCRIPTION,
~/ros2_ws/src/robomaster_ros/robomaster_description, the installed share/robomaster_description.
Phase 3's video venv already has all of this:  VIDEO_PYTHON="env -u PYTHONPATH ~/phase3_video_venv/bin/python"
Test:  python3 video_tools/ep3d.py   (writes ep3d_test.png in $OUT or /tmp)
"""
import json
import math
import os
from pathlib import Path

os.environ.setdefault('PYOPENGL_PLATFORM', 'egl')

import cv2                 # noqa: E402
import numpy as np         # noqa: E402
import pyrender            # noqa: E402
import trimesh             # noqa: E402
import yourdfpy            # noqa: E402

HERE = Path(__file__).resolve().parent


def description_dir():
    cands = []
    if os.environ.get('ROBOMASTER_DESCRIPTION'):
        cands.append(Path(os.environ['ROBOMASTER_DESCRIPTION']).expanduser())
    cands.append(Path('~/ros2_ws/src/robomaster_ros/robomaster_description').expanduser())
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.append(Path(get_package_share_directory('robomaster_description')))
    except Exception:
        pass
    for c in cands:
        if (c / 'meshes').is_dir():
            return c
    raise FileNotFoundError('robomaster_description meshes not found: set ROBOMASTER_DESCRIPTION=/path/to/'
                            'robomaster_ros/robomaster_description')


def look_at(eye, target, up=(0, 0, 1)):
    eye, target, up = map(np.asarray, (eye, target, up))
    z = eye - target
    z = z / np.linalg.norm(z)
    x = np.cross(up, z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, eye
    return T


def pose2d(x, y, th, z=0.0):
    T = np.eye(4)
    c, s = math.cos(th), math.sin(th)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:3, 3] = [x, y, z]
    return T


def _floor_texture(x0, x1, y0, y1, px_per_m=300):
    w, h = int((x1 - x0) * px_per_m), int((y1 - y0) * px_per_m)
    img = np.full((h, w, 3), (13, 19, 29), np.uint8)
    for gx in np.arange(math.ceil(x0 * 10) / 10, x1, 0.1):
        u = int((gx - x0) * px_per_m)
        major = abs(gx - round(gx * 2) / 2) < 1e-6
        cv2.line(img, (u, 0), (u, h), (46, 62, 84) if major else (27, 37, 52), 3 if major else 1)
    for gy in np.arange(math.ceil(y0 * 10) / 10, y1, 0.1):
        v = int((y1 - gy) * px_per_m)
        major = abs(gy - round(gy * 2) / 2) < 1e-6
        cv2.line(img, (0, v), (w, v), (46, 62, 84) if major else (27, 37, 52), 3 if major else 1)
    return img


def _quad(corners, img_rgb):
    """Textured quad from 4 corners (bottom-left, bottom-right, top-right, top-left of the image)."""
    from PIL import Image
    verts = np.asarray(corners, float)
    faces = np.array([[0, 1, 2], [0, 2, 3], [0, 2, 1], [0, 3, 2]])          # both sides visible
    uv = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], float)
    vis = trimesh.visual.TextureVisuals(uv=uv, image=Image.fromarray(img_rgb))
    return trimesh.Trimesh(vertices=verts, faces=faces, visual=vis, process=False)


class EPScene:
    def __init__(self, width=1000, height=400, tag=(2.0, 0.45), tag_size=0.155, path_length=1.20, front=0.16,
                 tag_facing_deg=20.0, eye=(-0.75, -1.05, 0.95), target=(0.55, 0.10, 0.05), yfov_deg=38.0):
        self.w, self.h = width, height
        self.tag, self.L, self.front = (float(tag[0]), float(tag[1])), float(path_length), float(front)
        desc = description_dir()
        urdf = yourdfpy.URDF.load(str(HERE / 'robomaster_ep.urdf'),
                                  filename_handler=lambda fname, **_: str(desc / fname.replace('package://robomaster_description/', '')),
                                  build_scene_graph=True, load_meshes=True)
        joints = json.loads((HERE / 'ep_joint_states_saved_arm_pose.json').read_text())
        urdf.update_cfg({k: v for k, v in joints.items() if k in urdf.actuated_joint_names})
        cam = urdf.get_transform('camera_optical_link', 'base_link')[:3, 3].copy()
        # the trial frame's +x is the camera side; if the URDF has the camera on its -x side, turn the model round
        self.flip = math.pi if cam[0] < 0 else 0.0
        self.cam_offset = np.array([abs(cam[0]), cam[1] if not self.flip else -cam[1], cam[2]])
        self.tag_z = float(self.cam_offset[2])                                   # vertical tag at camera height

        self.scene = pyrender.Scene(bg_color=[0.027, 0.043, 0.071, 1.0], ambient_light=[0.35, 0.35, 0.38])
        self.robot = pyrender.Node(name='robot', matrix=np.eye(4))
        self.scene.add_node(self.robot)
        for geom in urdf.scene.dump(concatenate=False):
            if 'collision' in str(getattr(geom, 'metadata', {}).get('name', '')):
                continue
            try:
                m = pyrender.Mesh.from_trimesh(geom, smooth=False)
            except Exception:
                geom.visual = trimesh.visual.ColorVisuals(geom, face_colors=[60, 64, 70, 255])
                m = pyrender.Mesh.from_trimesh(geom, smooth=False)
            self.scene.add(m, parent_node=self.robot)

        # floor with a 10 cm grid
        tx, ty = self.tag
        fx0, fx1, fy0, fy1 = -0.5, tx + 0.4, -0.6, max(ty + 0.4, 0.8)
        self.static = [self.scene.add(pyrender.Mesh.from_trimesh(_quad(
            [(fx0, fy0, 0), (fx1, fy0, 0), (fx1, fy1, 0), (fx0, fy1, 0)], _floor_texture(fx0, fx1, fy0, fy1)),
            smooth=False))]
        # the vertical tag (black square on a white card), facing the start turned toward the path
        marker = cv2.imread(str(HERE.parent / 'sim' / 'tag36h11_id3_8x8.png'), cv2.IMREAD_GRAYSCALE)
        marker = cv2.resize(marker, (160, 160), interpolation=cv2.INTER_NEAREST)
        card = cv2.copyMakeBorder(marker, 48, 48, 48, 48, cv2.BORDER_CONSTANT, value=255)
        card = cv2.cvtColor(np.ascontiguousarray(card[::-1]), cv2.COLOR_GRAY2RGB)
        normal = math.atan2(-ty, -tx) + math.radians(tag_facing_deg)
        right = np.array([-math.sin(normal), math.cos(normal), 0.0])            # viewer's right, facing the tag
        half = tag_size * 256 / 160 / 2
        c = np.array([tx, ty, self.tag_z])
        up = np.array([0, 0, half])
        self.static.append(self.scene.add(pyrender.Mesh.from_trimesh(_quad(
            [c - right * half - up, c + right * half - up, c + right * half + up, c - right * half + up], card),
            smooth=False)))
        # a post under the tag
        post = trimesh.creation.box(extents=(0.03, 0.03, self.tag_z - half))
        post.apply_translation((tx, ty, (self.tag_z - half) / 2))
        post.visual = trimesh.visual.ColorVisuals(post, face_colors=[110, 110, 115, 255])
        self.static.append(self.scene.add(pyrender.Mesh.from_trimesh(post, smooth=False)))

        camera = pyrender.PerspectiveCamera(yfov=math.radians(yfov_deg), aspectRatio=width / height)
        self.eye0, self.target0 = np.array(eye, float), np.array(target, float)
        self.cam_node = self.scene.add(camera, pose=look_at(eye, target))
        self.P = camera.get_projection_matrix(width, height)
        self.set_camera(eye, target)
        self.scene.add(pyrender.DirectionalLight(color=np.ones(3), intensity=3.2), pose=look_at((-0.5, -1.2, 2.0), (0.6, 0, 0)))
        self.scene.add(pyrender.DirectionalLight(color=np.ones(3), intensity=1.4), pose=look_at((1.8, 1.2, 1.5), (0.6, 0, 0)))
        self.renderer = pyrender.OffscreenRenderer(width, height)

    def set_camera(self, eye, target):
        self.cam_pose = look_at(eye, target)
        self.scene.set_pose(self.cam_node, self.cam_pose)
        self.V = np.linalg.inv(self.cam_pose)

    def follow(self, x):
        shift = np.array([0.6 * x, 0.0, 0.0])                  # half-follow: robot and tag both stay in view
        self.set_camera(self.eye0 + shift, self.target0 + shift)

    def robot_mask(self):
        for n in self.static:
            n.mesh.is_visible = False
        depth = self.renderer.render(self.scene, flags=pyrender.RenderFlags.DEPTH_ONLY)
        for n in self.static:
            n.mesh.is_visible = True
        return depth > 0

    def project(self, pts):
        pts = np.atleast_2d(np.asarray(pts, float))
        if pts.shape[1] == 2:
            pts = np.hstack([pts, np.zeros((len(pts), 1))])
        hom = np.hstack([pts, np.ones((len(pts), 1))]) @ (self.P @ self.V).T
        ndc = hom[:, :3] / hom[:, 3:4]
        return np.stack([(ndc[:, 0] + 1) / 2 * self.w, (1 - ndc[:, 1]) / 2 * self.h], 1)

    def _poly(self, img, pts, color, thick=3, closed=False):
        cv2.polylines(img, [(self.project(pts) * 16).astype(np.int32)], closed, color, thick, cv2.LINE_AA, shift=4)

    def _fill(self, img, pts, color, alpha):
        over = img.copy()
        cv2.fillPoly(over, [(self.project(pts) * 16).astype(np.int32)], color, cv2.LINE_AA, shift=4)
        cv2.addWeighted(over, alpha, img, 1 - alpha, 0, dst=img)

    def _label(self, img, xyz, text, color, scale=0.55):
        from textdraw import draw_text
        u, v = self.project([xyz])[0]
        draw_text(img, (u, v), text, color, size=int(44 * scale * self.w / 1280), weight='Bold')

    def camera_point(self, x, y, th):
        o = self.cam_offset
        return (x + o[0] * math.cos(th) - o[1] * math.sin(th), y + o[0] * math.sin(th) + o[1] * math.cos(th), o[2])

    def render(self, x, y, th, ekf_path=None, odom_path=None, P2=None, ray=None, ray_ok=True, ell_scale=5.0):
        """RGB image. ekf_path/odom_path: (N,2) floor points; P2: 2x2 position covariance; ray: bearing-fix strength
        0..1 (fades). Floor drawings go under the robot (robot pixels restored from a robot-only depth mask)."""
        self.scene.set_pose(self.robot, pose2d(x, y, th + self.flip))
        self.follow(x)
        color, _ = self.renderer.render(self.scene)
        base = np.ascontiguousarray(color[:, :, :3]).copy()
        mask = self.robot_mask()
        img = base.copy()
        for xl, col, lab in [(self.front, (165, 180, 190), 'START'),
                             (self.front + self.L, (180, 140, 255), f'END {self.L:.2f} m')]:
            self._poly(img, [(xl, -0.30, 0.003), (xl, 0.30, 0.003)], col, 2)
            self._label(img, (xl + 0.015, -0.34, 0.0), lab, col)
        self._poly(img, [(0, 0, 0.003), (self.L, 0, 0.003)], (90, 100, 115), 1)
        cx, cy, _ = self.camera_point(x, y, th)
        half, r = math.radians(35.3), 0.7                       # the camera's field of view on the floor
        self._fill(img, [(cx, cy), (cx + r * math.cos(th + half), cy + r * math.sin(th + half)),
                         (cx + r * math.cos(th - half), cy + r * math.sin(th - half))], (255, 181, 71), 0.10)
        if odom_path is not None and len(odom_path) > 1:
            self._poly(img, np.c_[odom_path, np.full(len(odom_path), 0.004)], (61, 220, 151), 3)
        if ekf_path is not None and len(ekf_path) > 1:
            self._poly(img, np.c_[ekf_path, np.full(len(ekf_path), 0.005)], (77, 163, 255), 4)
        if P2 is not None and np.all(np.isfinite(P2)):
            vals, vecs = np.linalg.eigh(P2)
            vals = np.sqrt(np.clip(vals, 1e-12, None)) * 2 * ell_scale
            a = np.linspace(0, 2 * math.pi, 64)
            pts = (vecs @ np.vstack([vals[0] * np.cos(a), vals[1] * np.sin(a)])).T + [x, y]
            pts3 = np.c_[pts, np.full(len(pts), 0.006)]
            self._fill(img, pts3, (77, 163, 255), 0.22)
            self._poly(img, pts3, (77, 163, 255), 2, closed=True)
        img[mask] = base[mask]
        if ray is not None and ray > 0:
            ov = img.copy()
            self._poly(ov, [self.camera_point(x, y, th), (self.tag[0], self.tag[1], self.tag_z)],
                       (255, 181, 71) if ray_ok else (255, 93, 108), 4)
            cv2.addWeighted(ov, ray, img, 1 - ray, 0, dst=img)
        return img


if __name__ == '__main__':
    import time
    t0 = time.time()
    sc = EPScene()
    print(f'scene built in {time.time() - t0:.1f} s, camera offset from the URDF {sc.cam_offset.round(3)}, '
          f'model turned round: {bool(sc.flip)}')
    path = np.c_[np.linspace(0, 0.7, 30), 0.01 * np.sin(np.linspace(0, 3, 30))]
    odo = np.c_[np.linspace(0, 0.72, 30), 0.02 * np.linspace(0, 1, 30)]
    img = sc.render(0.7, 0.01, 0.02, ekf_path=path, odom_path=odo, P2=np.diag([0.008 ** 2, 0.005 ** 2]), ray=0.8)
    out = Path(os.environ.get('OUT', '/tmp')) / 'ep3d_test.png'
    cv2.imwrite(str(out), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    print(out)
