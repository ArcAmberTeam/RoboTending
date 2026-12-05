"""Read-only OpenGL digital-twin widget for the existing Tk console."""

from __future__ import annotations

import math
import tkinter as tk
from tkinter import ttk

import numpy as np
from OpenGL import GL, GLU
from pyopengltk import OpenGLFrame

from robot_model import RobotModel, observation_to_urdf


class ArmOpenGLFrame(OpenGLFrame):
    def __init__(self, parent, model: RobotModel, on_error) -> None:
        self.model = model
        self.on_error = on_error
        self.transforms = None
        self.frames = None
        self.grasp_delta = np.eye(4, dtype=np.float64)
        self.display_lists = {}
        self.error = None
        self.dirty = True
        self.render_pending = None
        self.azimuth = -125.0
        self.elevation = 24.0
        self.distance = 1.12
        self.target = np.array((-0.035, 0.0, 0.245), dtype=np.float64)
        self.last_pointer = None
        super().__init__(parent, width=640, height=350)
        self.bind("<ButtonPress-1>", self._start_orbit)
        self.bind("<B1-Motion>", self._orbit)
        self.bind("<ButtonRelease-1>", lambda _event: setattr(self, "last_pointer", None))
        self.bind("<MouseWheel>", self._zoom)
        self.bind("<Button-4>", lambda _event: self._zoom_steps(-1))
        self.bind("<Button-5>", lambda _event: self._zoom_steps(1))

    def initgl(self) -> None:
        if self.error is not None:
            return
        try:
            GL.glEnable(GL.GL_DEPTH_TEST)
            GL.glEnable(GL.GL_LIGHTING)
            GL.glEnable(GL.GL_LIGHT0)
            GL.glEnable(GL.GL_COLOR_MATERIAL)
            GL.glColorMaterial(GL.GL_FRONT_AND_BACK, GL.GL_AMBIENT_AND_DIFFUSE)
            GL.glEnable(GL.GL_NORMALIZE)
            GL.glShadeModel(GL.GL_FLAT)
            GL.glLightfv(GL.GL_LIGHT0, GL.GL_POSITION, (0.7, -0.8, 1.2, 0.0))
            GL.glLightfv(GL.GL_LIGHT0, GL.GL_AMBIENT, (0.38, 0.40, 0.43, 1.0))
            GL.glLightfv(GL.GL_LIGHT0, GL.GL_DIFFUSE, (0.92, 0.94, 0.96, 1.0))
            GL.glClearColor(0.045, 0.065, 0.095, 1.0)
            if not self.display_lists:
                self._compile_model()
        except Exception as exc:
            self.error = str(exc)
            self.after_idle(lambda: self.on_error(str(exc)))

    def _compile_model(self) -> None:
        self.display_lists = {}
        for visuals in self.model.links.values():
            for visual in visuals:
                triangles = self.model.triangles[visual.mesh_path]
                list_id = GL.glGenLists(1)
                GL.glNewList(list_id, GL.GL_COMPILE)
                GL.glBegin(GL.GL_TRIANGLES)
                edges = triangles[:, 1] - triangles[:, 0]
                other = triangles[:, 2] - triangles[:, 0]
                normals = np.cross(edges, other)
                lengths = np.linalg.norm(normals, axis=1)
                valid = lengths > 1e-12
                normals[valid] /= lengths[valid, None]
                normals[~valid] = (0.0, 0.0, 1.0)
                for normal, vertices in zip(normals, triangles):
                    GL.glNormal3fv(normal)
                    for vertex in vertices:
                        GL.glVertex3fv(vertex)
                GL.glEnd()
                GL.glEndList()
                self.display_lists[visual.mesh_path] = (list_id, visual.color)

    def set_pose(self, observation: dict[str, float] | None) -> None:
        if observation is None:
            self.transforms = None
            self.frames = None
        else:
            self.transforms = self.model.forward_kinematics(observation_to_urdf(observation))
            self.frames = self.model.tool_frames(self.transforms, self.grasp_delta)
        self.request_render()

    def set_grasp_delta(self, delta: np.ndarray) -> None:
        delta = np.asarray(delta, dtype=np.float64)
        if delta.shape != (4, 4) or not np.all(np.isfinite(delta)):
            raise ValueError("抓取偏移必须是有限的 4×4 变换矩阵")
        self.grasp_delta = delta.copy()
        if self.transforms is not None:
            self.frames = self.model.tool_frames(self.transforms, self.grasp_delta)
        self.request_render()

    def reset_camera(self) -> None:
        self.azimuth = -125.0
        self.elevation = 24.0
        self.distance = 1.12
        self.request_render()

    def _start_orbit(self, event) -> None:
        self.last_pointer = (event.x, event.y)

    def _orbit(self, event) -> None:
        if self.last_pointer is not None:
            x, y = self.last_pointer
            self.azimuth -= (event.x - x) * 0.45
            self.elevation = min(85.0, max(-15.0, self.elevation + (event.y - y) * 0.35))
            self.request_render()
        self.last_pointer = (event.x, event.y)

    def _zoom(self, event) -> None:
        self._zoom_steps(-1 if event.delta > 0 else 1)

    def _zoom_steps(self, direction: int) -> None:
        self.distance = min(2.5, max(0.48, self.distance * (1.10 ** direction)))
        self.request_render()

    def request_render(self) -> None:
        self.dirty = True
        if self.render_pending is None and self.winfo_exists():
            self.render_pending = self.after_idle(self._flush_render)

    def _flush_render(self) -> None:
        self.render_pending = None
        if not self.dirty or not self.context_created or not self.winfo_ismapped():
            return
        try:
            self.tkMakeCurrent()
            self.redraw()
            self.tkSwapBuffers()
            self.dirty = False
        except tk.TclError:
            pass
        except Exception as exc:
            self.error = str(exc)
            self.on_error(str(exc))

    def redraw(self) -> None:
        width = max(1, self.winfo_width())
        height = max(1, self.winfo_height())
        GL.glViewport(0, 0, width, height)
        GL.glClear(GL.GL_COLOR_BUFFER_BIT | GL.GL_DEPTH_BUFFER_BIT)
        GL.glMatrixMode(GL.GL_PROJECTION)
        GL.glLoadIdentity()
        GLU.gluPerspective(38.0, width / height, 0.015, 8.0)
        GL.glMatrixMode(GL.GL_MODELVIEW)
        GL.glLoadIdentity()
        az = math.radians(self.azimuth)
        el = math.radians(self.elevation)
        eye = self.target + self.distance * np.array(
            (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
        )
        GLU.gluLookAt(*eye, *self.target, 0.0, 0.0, 1.0)
        self._draw_grid()
        if self.transforms is None or self.error is not None:
            return
        for link, visuals in self.model.links.items():
            transform = self.transforms[link]
            for visual in visuals:
                list_id, color = self.display_lists[visual.mesh_path]
                GL.glPushMatrix()
                GL.glMultMatrixd(np.ascontiguousarray((transform @ visual.origin).T))
                GL.glColor4fv(color)
                GL.glCallList(list_id)
                GL.glPopMatrix()
        if self.frames is not None:
            self._draw_tool_frames()

    def _draw_tool_frames(self) -> None:
        end = self.frames["end"]
        center = self.frames["gripper"]
        grasp = self.frames["grasp"]
        GL.glDisable(GL.GL_LIGHTING)
        GL.glDisable(GL.GL_LINE_STIPPLE)
        self._draw_frame_axes(end, 0.050)
        self._draw_frame_axes(grasp, 0.080)
        GL.glEnable(GL.GL_LINE_STIPPLE)
        GL.glLineStipple(2, 0x3333)
        GL.glLineWidth(1.5)
        GL.glColor3f(0.80, 0.84, 0.88)
        GL.glBegin(GL.GL_LINES)
        GL.glVertex3fv(end[:3, 3])
        GL.glVertex3fv(center[:3, 3])
        if not np.allclose(center[:3, 3], grasp[:3, 3]):
            GL.glVertex3fv(center[:3, 3])
            GL.glVertex3fv(grasp[:3, 3])
        GL.glEnd()
        GL.glDisable(GL.GL_LINE_STIPPLE)
        for transform, size, color in (
            (end, 7.0, (0.20, 0.90, 1.00)),
            (center, 6.0, (1.00, 1.00, 1.00)),
            (grasp, 10.0, (1.00, 0.78, 0.12)),
        ):
            GL.glPointSize(size)
            GL.glColor3fv(color)
            GL.glBegin(GL.GL_POINTS)
            GL.glVertex3fv(transform[:3, 3])
            GL.glEnd()
        GL.glEnable(GL.GL_LIGHTING)

    @staticmethod
    def _draw_frame_axes(transform: np.ndarray, length: float) -> None:
        GL.glLineWidth(2.5)
        GL.glBegin(GL.GL_LINES)
        for axis, color in enumerate(((0.95, 0.30, 0.28), (0.35, 0.82, 0.48), (0.30, 0.62, 0.98))):
            GL.glColor3fv(color)
            GL.glVertex3fv(transform[:3, 3])
            GL.glVertex3fv(transform[:3, 3] + transform[:3, axis] * length)
        GL.glEnd()

    def _draw_grid(self) -> None:
        GL.glDisable(GL.GL_LIGHTING)
        GL.glLineWidth(1.0)
        GL.glBegin(GL.GL_LINES)
        for index in range(-6, 7):
            value = index * 0.1
            GL.glColor3f(0.19, 0.25, 0.31) if index else GL.glColor3f(0.28, 0.35, 0.42)
            GL.glVertex3f(value, -0.6, 0.0)
            GL.glVertex3f(value, 0.6, 0.0)
            GL.glVertex3f(-0.6, value, 0.0)
            GL.glVertex3f(0.6, value, 0.0)
        for start, end, color in (
            ((0, 0, 0.002), (0.18, 0, 0.002), (0.95, 0.30, 0.28)),
            ((0, 0, 0.002), (0, 0.18, 0.002), (0.35, 0.82, 0.48)),
            ((0, 0, 0.002), (0, 0, 0.18), (0.30, 0.62, 0.98)),
        ):
            GL.glColor3fv(color)
            GL.glVertex3fv(start)
            GL.glVertex3fv(end)
        GL.glEnd()
        GL.glEnable(GL.GL_LIGHTING)


class RobotViewer(ttk.Frame):
    """Owns model loading and exposes a narrow, exception-safe UI interface."""

    def __init__(self, parent) -> None:
        super().__init__(parent)
        self.model = RobotModel()
        self.status_var = tk.StringVar(value="等待 Follower 真实关节反馈")
        header = ttk.Frame(self)
        header.pack(fill="x", pady=(0, 6))
        ttk.Label(header, textvariable=self.status_var, style="Muted.TLabel").pack(side="left")
        ttk.Button(header, text="重置视角", command=self.reset_camera, width=10).pack(side="right")
        try:
            self.canvas = ArmOpenGLFrame(self, self.model, self._on_gl_error)
            self.canvas.pack(fill="both", expand=True)
        except Exception:
            self.canvas = None
            raise
        ttk.Label(
            self,
            text=(
                "END 青点＋短轴 · CENTER 白点 · GRASP 黄点＋长轴　　"
                "X 红 / Y 绿 / Z 蓝 · 拖动旋转 / 滚轮缩放"
            ),
            style="Muted.TLabel",
        ).pack(anchor="w", pady=(5, 0))
        self.ready = True

    def set_observation(self, observation: dict[str, float] | None) -> None:
        if self.canvas is None or not self.ready:
            return
        try:
            self.canvas.set_pose(observation)
            if observation is None:
                self.status_var.set("等待 Follower 真实关节反馈")
            else:
                position = self.canvas.frames["grasp"][:3, 3]
                self.status_var.set(
                    f"GRASP 基座坐标：X {position[0]:+.3f} · Y {position[1]:+.3f} · "
                    f"Z {position[2]:+.3f} m（实时反馈，只读）"
                )
        except Exception as exc:
            self._on_gl_error(str(exc))

    def set_grasp_delta(self, delta: np.ndarray) -> None:
        if self.canvas is not None and self.ready:
            self.canvas.set_grasp_delta(delta)
            if self.canvas.frames is not None:
                self.set_observation_from_current_pose()

    def set_observation_from_current_pose(self) -> None:
        position = self.canvas.frames["grasp"][:3, 3]
        self.status_var.set(
            f"GRASP 基座坐标：X {position[0]:+.3f} · Y {position[1]:+.3f} · "
            f"Z {position[2]:+.3f} m（实时反馈，只读）"
        )

    def reset_camera(self) -> None:
        if self.canvas is not None and self.ready:
            self.canvas.reset_camera()

    def _on_gl_error(self, message: str) -> None:
        self.ready = False
        self.status_var.set(f"三维显示暂不可用：{message}；原遥操作功能不受影响")
