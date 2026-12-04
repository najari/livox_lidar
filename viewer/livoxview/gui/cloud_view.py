"""3D point cloud view: QOpenGLWidget, orbit camera, GPU ring buffer mirroring cloud.PointRing.

Only slots written since the last frame are uploaded (glBufferSubData). Accumulation
window, colouring and tag filtering are shader uniforms, so changing them costs nothing.
"""
from __future__ import annotations

import ctypes
import math
import time

import numpy as np
from OpenGL import GL
from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QSurfaceFormat
from PySide6.QtOpenGLWidgets import QOpenGLWidget

from ..cloud import PointRing

COLOR_MODES = {"reflectivity": 0, "distance": 1, "height": 2, "single": 3}

POINT_VS = """
#version 330 core
layout(location = 0) in vec4 a_pos_t;   // x, y, z (m), t (s, relative)
layout(location = 1) in uvec2 a_rt;     // reflectivity, tag
uniform mat4 u_mvp;
uniform float u_now;
uniform float u_window;
uniform int u_mode;
uniform int u_hide_tag;
uniform float u_size;
uniform vec2 u_range;
uniform vec3 u_single;
out vec3 v_color;

vec3 turbo(float x) {
    // Polynomial fit of Google's Turbo colormap (Mikhailov 2019).
    x = clamp(x, 0.0, 1.0);
    vec4 kr = vec4(0.13572138, 4.61539260, -42.66032258, 132.13108234);
    vec4 kg = vec4(0.09140261, 2.19418839, 4.84296658, -14.18503333);
    vec4 kb = vec4(0.10667330, 12.64194608, -60.58204836, 110.36276771);
    vec2 kr2 = vec2(-152.94239396, 59.28637943);
    vec2 kg2 = vec2(4.27729857, 2.82956604);
    vec2 kb2 = vec2(-89.90310912, 27.34824973);
    vec4 v4 = vec4(1.0, x, x * x, x * x * x);
    vec2 v2 = v4.zw * v4.z;
    return vec3(dot(v4, kr) + dot(v2, kr2), dot(v4, kg) + dot(v2, kg2), dot(v4, kb) + dot(v2, kb2));
}

void main() {
    float age = u_now - a_pos_t.w;
    bool hidden = age > u_window || age < -0.5 || (u_hide_tag == 1 && (a_rt.y & 63u) != 0u);
    if (hidden) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);   // outside the clip volume
        gl_PointSize = 0.0;
        v_color = vec3(0.0);
        return;
    }
    gl_Position = u_mvp * vec4(a_pos_t.xyz, 1.0);
    gl_PointSize = u_size;
    float v;
    if (u_mode == 0) {
        // Livox: 0-150 diffuse targets, 151-255 retro-reflectors. Give diffuse most of the scale.
        float r = float(a_rt.x);
        v = r <= 150.0 ? r / 150.0 * 0.8 : 0.8 + (r - 150.0) / 105.0 * 0.2;
    } else if (u_mode == 1) {
        v = (length(a_pos_t.xyz) - u_range.x) / (u_range.y - u_range.x);
    } else {
        v = (a_pos_t.z - u_range.x) / (u_range.y - u_range.x);
    }
    v_color = u_mode == 3 ? u_single : turbo(v);
}
"""

POINT_FS = """
#version 330 core
in vec3 v_color;
out vec4 frag;
uniform int u_round;
void main() {
    if (u_round == 1) {
        vec2 c = gl_PointCoord - vec2(0.5);
        if (dot(c, c) > 0.25) discard;
    }
    frag = vec4(v_color, 1.0);
}
"""

LINE_VS = """
#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_color;
uniform mat4 u_mvp;
out vec3 v_color;
void main() { gl_Position = u_mvp * vec4(a_pos, 1.0); v_color = a_color; }
"""

LINE_FS = """
#version 330 core
in vec3 v_color;
out vec4 frag;
void main() { frag = vec4(v_color, 1.0); }
"""


def _compile(vs: str, fs: str) -> int:
    def shader(src, kind):
        sh = GL.glCreateShader(kind)
        GL.glShaderSource(sh, src)
        GL.glCompileShader(sh)
        if not GL.glGetShaderiv(sh, GL.GL_COMPILE_STATUS):
            raise RuntimeError(GL.glGetShaderInfoLog(sh).decode())
        return sh
    prog = GL.glCreateProgram()
    v, f = shader(vs, GL.GL_VERTEX_SHADER), shader(fs, GL.GL_FRAGMENT_SHADER)
    GL.glAttachShader(prog, v)
    GL.glAttachShader(prog, f)
    GL.glLinkProgram(prog)
    if not GL.glGetProgramiv(prog, GL.GL_LINK_STATUS):
        raise RuntimeError(GL.glGetProgramInfoLog(prog).decode())
    GL.glDeleteShader(v)
    GL.glDeleteShader(f)
    return prog


def perspective(fovy_deg: float, aspect: float, near: float, far: float) -> np.ndarray:
    f = 1.0 / math.tan(math.radians(fovy_deg) / 2)
    m = np.zeros((4, 4), np.float32)
    m[0, 0] = f / aspect
    m[1, 1] = f
    m[2, 2] = (far + near) / (near - far)
    m[2, 3] = 2 * far * near / (near - far)
    m[3, 2] = -1
    return m


def look_at(eye: np.ndarray, target: np.ndarray, up: np.ndarray) -> np.ndarray:
    f = target - eye
    f = f / np.linalg.norm(f)
    s = np.cross(f, up)
    s = s / np.linalg.norm(s)
    u = np.cross(s, f)
    m = np.eye(4, dtype=np.float32)
    m[0, :3], m[1, :3], m[2, :3] = s, u, -f
    m[:3, 3] = -m[:3, :3] @ eye
    return m


class OrbitCamera:
    """Z-up orbit camera around a target point."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.target = np.array([0.0, 0.0, 0.0], np.float32)
        self.distance = 18.0
        self.azimuth = -135.0   # degrees, around +z
        self.elevation = 35.0   # degrees above the xy plane
        self.fov = 50.0

    def eye(self) -> np.ndarray:
        az, el = math.radians(self.azimuth), math.radians(self.elevation)
        d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)], np.float32)
        return self.target + d * self.distance

    def view(self) -> np.ndarray:
        return look_at(self.eye(), self.target, np.array([0, 0, 1], np.float32))

    def mvp(self, aspect: float) -> np.ndarray:
        near = max(0.01, self.distance * 0.002)
        return perspective(self.fov, aspect, near, max(500.0, self.distance * 20)) @ self.view()

    def rotate(self, dx: float, dy: float):
        self.azimuth -= dx * 0.4
        self.elevation = max(-89.0, min(89.0, self.elevation + dy * 0.4))

    def pan(self, dx: float, dy: float, height_px: int):
        scale = 2 * self.distance * math.tan(math.radians(self.fov) / 2) / max(height_px, 1)
        v = self.view()
        right, up = v[0, :3], v[1, :3]
        self.target = (self.target - right * dx * scale + up * dy * scale).astype(np.float32)

    def zoom(self, steps: float):
        self.distance = float(np.clip(self.distance * (0.85 ** steps), 0.2, 400.0))


def _grid_lines(half: int = 20, step: float = 1.0, z: float = 0.0) -> np.ndarray:
    verts = []
    for i in range(-half, half + 1):
        major = i % 5 == 0
        c = (0.30, 0.31, 0.34) if major else (0.19, 0.20, 0.22)
        verts += [(i * step, -half * step, z, *c), (i * step, half * step, z, *c),
                  (-half * step, i * step, z, *c), (half * step, i * step, z, *c)]
    axes = [((1, 0, 0), (0.95, 0.30, 0.30)), ((0, 1, 0), (0.35, 0.85, 0.35)), ((0, 0, 1), (0.35, 0.55, 1.0))]
    for d, c in axes:
        verts += [(0, 0, 0, *c), (d[0] * 1.5, d[1] * 1.5, d[2] * 1.5, *c)]
    return np.array(verts, np.float32)


class CloudView(QOpenGLWidget):
    fpsChanged = Signal(float)

    def __init__(self, ring: PointRing, parent=None):
        super().__init__(parent)
        fmt = QSurfaceFormat()
        fmt.setVersion(3, 3)
        fmt.setProfile(QSurfaceFormat.OpenGLContextProfile.CoreProfile)
        fmt.setDepthBufferSize(24)
        fmt.setSamples(0)
        fmt.setSwapInterval(0)
        self.setFormat(fmt)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setMinimumSize(320, 240)
        self.ring = ring
        self.camera = OrbitCamera()
        self.window_s = 1.0
        self.color_mode = "reflectivity"
        self.point_size = 2.0
        self.hide_tagged = False
        self.grid_visible = True
        self.ground_z = 0.0
        self.height_range = (-1.5, 3.0)
        self.distance_range = (0.0, 20.0)
        self.gl_error: str | None = None
        self._pending: list[tuple[int, int]] = []
        self._uploaded_generation = -1
        self._initialized = False
        self._last_mouse = QPointF()
        self._frames = 0
        self._fps_t0 = time.perf_counter()
        self.fps = 0.0
        self.upload_bytes = 0
        self.bench = False
        self.paint_ms: list[float] = []

    # ------------------------------------------------------------ data
    def mark_dirty(self, ranges: list[tuple[int, int]]) -> None:
        self._pending.extend(ranges)

    def _upload(self):
        ring = self.ring
        if self._uploaded_generation != ring.generation:
            self._pending = [(0, ring.capacity)]
            self._uploaded_generation = ring.generation
        if not self._pending:
            return
        # merge to at most a few calls
        ranges = sorted(self._pending)
        self._pending = []
        merged = [list(ranges[0])]
        for a, b in ranges[1:]:
            if a <= merged[-1][1]:
                merged[-1][1] = max(merged[-1][1], b)
            else:
                merged.append([a, b])
        for a, b in merged:
            if b <= a:
                continue
            pos_t = np.empty((b - a, 4), np.float32)
            pos_t[:, :3] = ring.xyz[a:b]
            pos_t[:, 3] = ring.t[a:b]
            rt = np.empty((b - a, 2), np.uint8)
            rt[:, 0] = ring.refl[a:b]
            rt[:, 1] = ring.tag[a:b]
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._vbo_pos)
            GL.glBufferSubData(GL.GL_ARRAY_BUFFER, a * 16, pos_t.nbytes, pos_t)
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._vbo_rt)
            GL.glBufferSubData(GL.GL_ARRAY_BUFFER, a * 2, rt.nbytes, rt)
            self.upload_bytes += pos_t.nbytes + rt.nbytes

    # ------------------------------------------------------------ GL lifecycle
    def initializeGL(self):
        try:
            self._init_gl()
            self._initialized = True
        except Exception as e:  # shown by the main window instead of crashing
            self.gl_error = f"OpenGL 초기화 실패: {e}"

    def _init_gl(self):
        self._prog = _compile(POINT_VS, POINT_FS)
        self._line_prog = _compile(LINE_VS, LINE_FS)
        cap = self.ring.capacity
        self._vao = GL.glGenVertexArrays(1)
        GL.glBindVertexArray(self._vao)
        self._vbo_pos = GL.glGenBuffers(1)
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._vbo_pos)
        GL.glBufferData(GL.GL_ARRAY_BUFFER, cap * 16, None, GL.GL_DYNAMIC_DRAW)
        GL.glEnableVertexAttribArray(0)
        GL.glVertexAttribPointer(0, 4, GL.GL_FLOAT, GL.GL_FALSE, 16, ctypes.c_void_p(0))
        self._vbo_rt = GL.glGenBuffers(1)
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._vbo_rt)
        GL.glBufferData(GL.GL_ARRAY_BUFFER, cap * 2, None, GL.GL_DYNAMIC_DRAW)
        GL.glEnableVertexAttribArray(1)
        GL.glVertexAttribIPointer(1, 2, GL.GL_UNSIGNED_BYTE, 2, ctypes.c_void_p(0))
        GL.glBindVertexArray(0)
        self._uploaded_generation = -1  # new context: upload everything

        self._line_vao = GL.glGenVertexArrays(1)
        self._line_vbo = GL.glGenBuffers(1)
        self._set_grid()
        self._u = {n: GL.glGetUniformLocation(self._prog, n) for n in
                   ("u_mvp", "u_now", "u_window", "u_mode", "u_hide_tag", "u_size", "u_range", "u_single", "u_round")}
        self._lu_mvp = GL.glGetUniformLocation(self._line_prog, "u_mvp")
        GL.glEnable(GL.GL_DEPTH_TEST)
        GL.glEnable(GL.GL_PROGRAM_POINT_SIZE)

    def _set_grid(self):
        lines = _grid_lines(z=self.ground_z)
        self._line_count = len(lines)
        GL.glBindVertexArray(self._line_vao)
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._line_vbo)
        GL.glBufferData(GL.GL_ARRAY_BUFFER, lines.nbytes, lines, GL.GL_STATIC_DRAW)
        GL.glEnableVertexAttribArray(0)
        GL.glVertexAttribPointer(0, 3, GL.GL_FLOAT, GL.GL_FALSE, 24, ctypes.c_void_p(0))
        GL.glEnableVertexAttribArray(1)
        GL.glVertexAttribPointer(1, 3, GL.GL_FLOAT, GL.GL_FALSE, 24, ctypes.c_void_p(12))
        GL.glBindVertexArray(0)

    def set_ground(self, z: float):
        self.ground_z = z
        if self._initialized:
            self.makeCurrent()
            self._set_grid()
            self.doneCurrent()

    def resizeGL(self, w, h):
        pass  # viewport is set every frame (handles device pixel ratio)

    def paintGL(self):
        t_start = time.perf_counter()
        dpr = self.devicePixelRatioF()
        w, h = int(self.width() * dpr), int(self.height() * dpr)
        GL.glViewport(0, 0, w, h)
        GL.glClearColor(0.07, 0.075, 0.085, 1.0)
        GL.glClear(GL.GL_COLOR_BUFFER_BIT | GL.GL_DEPTH_BUFFER_BIT)
        if not self._initialized:
            return
        self._upload()
        mvp = self.camera.mvp(w / max(h, 1))
        mvp_gl = np.ascontiguousarray(mvp.T, np.float32)  # GL expects column-major

        if self.grid_visible:
            GL.glUseProgram(self._line_prog)
            GL.glUniformMatrix4fv(self._lu_mvp, 1, GL.GL_FALSE, mvp_gl)
            GL.glBindVertexArray(self._line_vao)
            GL.glDrawArrays(GL.GL_LINES, 0, self._line_count)

        GL.glUseProgram(self._prog)
        u = self._u
        GL.glUniformMatrix4fv(u["u_mvp"], 1, GL.GL_FALSE, mvp_gl)
        GL.glUniform1f(u["u_now"], float(self.ring.now))
        GL.glUniform1f(u["u_window"], float(self.window_s))
        GL.glUniform1i(u["u_mode"], COLOR_MODES.get(self.color_mode, 0))
        GL.glUniform1i(u["u_hide_tag"], int(self.hide_tagged))
        GL.glUniform1f(u["u_size"], float(self.point_size * dpr))
        rng = self.distance_range if self.color_mode == "distance" else self.height_range
        GL.glUniform2f(u["u_range"], float(rng[0]), float(rng[1]))
        GL.glUniform3f(u["u_single"], 0.85, 0.88, 0.92)
        GL.glUniform1i(u["u_round"], int(self.point_size >= 3))
        GL.glBindVertexArray(self._vao)
        GL.glDrawArrays(GL.GL_POINTS, 0, self.ring.capacity)
        GL.glBindVertexArray(0)
        GL.glUseProgram(0)
        if self.bench:
            GL.glFinish()  # measure real GPU time (benchmark mode only: it stalls the pipeline)
            self.paint_ms.append((time.perf_counter() - t_start) * 1000)

        self._frames += 1
        now = time.perf_counter()
        if now - self._fps_t0 >= 1.0:
            self.fps = self._frames / (now - self._fps_t0)
            self._frames, self._fps_t0 = 0, now
            self.fpsChanged.emit(self.fps)

    # ------------------------------------------------------------ input
    def mousePressEvent(self, e):
        self._last_mouse = e.position()

    def mouseMoveEvent(self, e):
        p = e.position()
        dx, dy = p.x() - self._last_mouse.x(), p.y() - self._last_mouse.y()
        self._last_mouse = p
        if e.buttons() & Qt.MouseButton.LeftButton:
            self.camera.rotate(dx, dy)
        elif e.buttons() & (Qt.MouseButton.RightButton | Qt.MouseButton.MiddleButton):
            self.camera.pan(dx, dy, self.height())
        else:
            return
        self.update()

    def wheelEvent(self, e):
        self.camera.zoom(e.angleDelta().y() / 120.0)
        self.update()

    def mouseDoubleClickEvent(self, e):
        self.reset_view()

    def keyPressEvent(self, e):
        if e.key() == Qt.Key.Key_R:
            self.reset_view()
        else:
            super().keyPressEvent(e)

    def reset_view(self):
        self.camera.reset()
        self.update()
