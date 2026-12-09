"""Desktop viewport for the CAD visuals, independent of ROS and Gazebo."""

from ctypes import c_void_p
from pathlib import Path
from time import perf_counter

import numpy as np
import pygame as pg
from OpenGL import GL as gl
from OpenGL.GLU import gluLookAt, gluPerspective


WIDTH, HEIGHT, SIDEBAR = 1100, 660, 328
VIEW = WIDTH - SIDEBAR
PANEL = (234, 233, 227)
INK = (26, 34, 38)
MUTED = (76, 87, 88)
TEAL = (11, 97, 89)
AXES = ((0.92, 0.30, 0.20), (0.40, 0.78, 0.36), (0.29, 0.62, 0.97))
SLIDER_Y = 235
SLIDER_ROW = 38
SLIDER_START, SLIDER_WIDTH = 53, 188
FPS_CAP = 60


class View:
    def __init__(self, model, skeleton=False):
        pg.init()
        pg.display.set_mode((WIDTH, HEIGHT), pg.OPENGL | pg.DOUBLEBUF)
        pg.display.set_caption("Terra | 0596 Arm")
        self.clock = pg.time.Clock()
        self.font = pg.font.SysFont("Segoe UI", 15)
        self.heading = pg.font.SysFont("Segoe UI", 29, bold=True)
        self.mono = pg.font.SysFont("Consolas", 18)
        self.panel = pg.Surface((SIDEBAR, HEIGHT))
        self.texture = gl.glGenTextures(1)
        gl.glBindTexture(gl.GL_TEXTURE_2D, self.texture)
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MIN_FILTER, gl.GL_NEAREST)
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MAG_FILTER, gl.GL_NEAREST)
        gl.glTexImage2D(
            gl.GL_TEXTURE_2D, 0, gl.GL_RGBA, SIDEBAR, HEIGHT, 0,
            gl.GL_RGBA, gl.GL_UNSIGNED_BYTE, None,
        )
        gl.glEnable(gl.GL_NORMALIZE)
        gl.glEnable(gl.GL_COLOR_MATERIAL)
        gl.glLightfv(gl.GL_LIGHT0, gl.GL_AMBIENT, (0.37, 0.37, 0.40, 1))
        gl.glLightfv(gl.GL_LIGHT0, gl.GL_DIFFUSE, (0.85, 0.82, 0.75, 1))
        gl.glClearColor(0.091, 0.120, 0.141, 1)
        self.azimuth, self.elevation, self.distance = -56.0, 25.0, 1.38
        self.meshes = [] if skeleton else [
            (visual, *self.upload(visual.path)) for visual in model.visuals
        ]
        self.panel_key = None

    @staticmethod
    def upload(path):
        """Upload the exact binary STL triangles once, in vertex/normal order."""
        if not path.is_file():
            raise FileNotFoundError(f"Missing CAD mesh: {path}. Use --skeleton for a frame-only view.")
        facets = np.fromfile(path, dtype=[
            ("normal", "<f4", 3), ("vertex", "<f4", (3, 3)), ("attribute", "<u2"),
        ], offset=84)
        with path.open("rb") as stl:
            stl.seek(80)
            expected = int.from_bytes(stl.read(4), "little")
        if not expected or len(facets) != expected or path.stat().st_size != 84 + 50 * expected:
            raise ValueError(f"Invalid binary STL: {path}")
        vertices = np.empty((len(facets), 3, 6), dtype=np.float32)
        vertices[:, :, :3] = facets["vertex"]
        vertices[:, :, 3:] = facets["normal"][:, None, :]
        buffer = gl.glGenBuffers(1)
        gl.glBindBuffer(gl.GL_ARRAY_BUFFER, buffer)
        gl.glBufferData(gl.GL_ARRAY_BUFFER, vertices.nbytes, vertices, gl.GL_STATIC_DRAW)
        gl.glBindBuffer(gl.GL_ARRAY_BUFFER, 0)
        return buffer, len(facets) * 3

    def orbit(self, dx, dy):
        self.azimuth -= dx * 0.35
        self.elevation = float(np.clip(self.elevation + dy * 0.28, -12, 85))

    def zoom(self, wheel):
        self.distance = float(np.clip(self.distance * 0.90**wheel, 0.55, 4.0))

    def draw_scene(self, links, point, attitude, target):
        gl.glViewport(0, 0, VIEW, HEIGHT)
        gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glMatrixMode(gl.GL_PROJECTION)
        gl.glLoadIdentity()
        gluPerspective(42, VIEW / HEIGHT, 0.025, 15)
        gl.glMatrixMode(gl.GL_MODELVIEW)
        gl.glLoadIdentity()
        azimuth, elevation = np.deg2rad((self.azimuth, self.elevation))
        center = np.array([0.13, 0, 0.38])
        eye = center + self.distance * np.array([
            np.cos(azimuth) * np.cos(elevation),
            np.sin(azimuth) * np.cos(elevation), np.sin(elevation),
        ])
        gluLookAt(*eye, *center, 0, 0, 1)
        gl.glLightfv(gl.GL_LIGHT0, gl.GL_POSITION, (-0.3, -0.7, 1.6, 0))
        gl.glBegin(gl.GL_LINES)
        for i in range(-12, 13):
            grid = i / 10
            gl.glColor3f(*(0.28, 0.34, 0.38) if i % 5 == 0 else (0.15, 0.20, 0.23))
            gl.glVertex3f(grid, -1.2, -0.002)
            gl.glVertex3f(grid, 1.2, -0.002)
            gl.glVertex3f(-1.2, grid, -0.002)
            gl.glVertex3f(1.2, grid, -0.002)
        gl.glEnd()
        if self.meshes:
            gl.glEnable(gl.GL_LIGHTING)
            gl.glEnable(gl.GL_LIGHT0)
            gl.glEnableClientState(gl.GL_VERTEX_ARRAY)
            gl.glEnableClientState(gl.GL_NORMAL_ARRAY)
            for visual, buffer, count in self.meshes:
                gl.glPushMatrix()
                pose = links[visual.link] @ visual.transform
                gl.glMultMatrixf(np.ascontiguousarray(pose.T, dtype=np.float32))
                gl.glColor3f(*(0.50, 0.58, 0.62) if visual.link in (0, 3, 6) else (0.74, 0.28, 0.19))
                gl.glBindBuffer(gl.GL_ARRAY_BUFFER, buffer)
                gl.glVertexPointer(3, gl.GL_FLOAT, 24, c_void_p(0))
                gl.glNormalPointer(gl.GL_FLOAT, 24, c_void_p(12))
                gl.glDrawArrays(gl.GL_TRIANGLES, 0, count)
                gl.glPopMatrix()
            gl.glBindBuffer(gl.GL_ARRAY_BUFFER, 0)
            gl.glDisableClientState(gl.GL_VERTEX_ARRAY)
            gl.glDisableClientState(gl.GL_NORMAL_ARRAY)
            gl.glDisable(gl.GL_LIGHTING)
        else:
            gl.glColor3f(0.92, 0.54, 0.31)
            gl.glLineWidth(3)
            gl.glBegin(gl.GL_LINE_STRIP)
            for link in links:
                gl.glVertex3dv(link[:3, 3])
            gl.glVertex3dv(point)
            gl.glEnd()

        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glLineWidth(2)
        gl.glBegin(gl.GL_LINES)
        for position, rotation, length in ((np.zeros(3), np.eye(3), 0.12), (point, attitude, 0.095)):
            for i, color in enumerate(AXES):
                gl.glColor3f(*color)
                gl.glVertex3dv(position)
                gl.glVertex3dv(position + length * rotation[:, i])
        if target is not None:
            gl.glColor3f(1.0, 0.82, 0.40)
            for direction in np.eye(3) * 0.015:
                gl.glVertex3dv(target - direction)
                gl.glVertex3dv(target + direction)
        gl.glEnd()
        gl.glLineWidth(1)

    def draw_panel(self, angles, point, rpy, mode, step, status):
        key = (tuple(angles.round(1)), tuple(point.round(4)), tuple(rpy.round(1)), mode, step, status)
        if key != self.panel_key:
            self.panel_key = key
            self.panel.fill(PANEL)
            label = self.label
            label("CORNELL MARS ROVER", 24, 24, MUTED)
            label("0596 Arm", 24, 42, INK, self.heading)
            label("Tool pose / arm base", 24, 100, TEAL)
            label("        X        Y        Z", 23, 124, MUTED, self.mono)
            label(f"mm {point[0]*1000:8.1f} {point[1]*1000:8.1f} {point[2]*1000:8.1f}", 18, 145, INK, self.mono)
            label(f"RPY   {rpy[0]:7.1f} {rpy[1]:7.1f} {rpy[2]:7.1f}°", 20, 170, INK, self.mono)
            pg.draw.line(self.panel, (180, 187, 180), (24, 199), (304, 199))
            label("Joint angles", 24, 209, TEAL)
            for i, angle in enumerate(angles):
                y = SLIDER_Y + SLIDER_ROW * i
                limit = 90 if i == 1 else 180
                knob = SLIDER_START + int((angle / limit + 1) * SLIDER_WIDTH / 2)
                label(f"J{i+1}", 24, y + 2)
                pg.draw.line(self.panel, (161, 177, 170), (SLIDER_START, y + 12),
                             (SLIDER_START + SLIDER_WIDTH, y + 12), 2)
                pg.draw.circle(self.panel, TEAL, (knob, y + 12), 5)
                label(f"{angle:6.1f}°", 246, y + 1, INK, self.mono)
            pg.draw.line(self.panel, (180, 187, 180), (24, 461), (304, 461))
            label(f"{mode}  ·  {step}", 24, 478, TEAL)
            label("← → X    ↑ ↓ Y    PgUp / PgDn Z", 24, 505)
            label("Tab pose mode    Shift finer    Home CAD zero", 24, 529)
            label("Right drag orbit    Scroll zoom", 24, 553)
            label(status, 24, 590, INK)
            gl.glBindTexture(gl.GL_TEXTURE_2D, self.texture)
            gl.glTexSubImage2D(
                gl.GL_TEXTURE_2D, 0, 0, 0, SIDEBAR, HEIGHT, gl.GL_RGBA,
                gl.GL_UNSIGNED_BYTE, pg.image.tobytes(self.panel, "RGBA", True),
            )
        gl.glViewport(VIEW, 0, SIDEBAR, HEIGHT)
        gl.glMatrixMode(gl.GL_PROJECTION)
        gl.glLoadIdentity()
        gl.glMatrixMode(gl.GL_MODELVIEW)
        gl.glLoadIdentity()
        gl.glColor3f(1, 1, 1)
        gl.glEnable(gl.GL_TEXTURE_2D)
        gl.glBindTexture(gl.GL_TEXTURE_2D, self.texture)
        gl.glBegin(gl.GL_QUADS)
        for u, v in ((0, 0), (1, 0), (1, 1), (0, 1)):
            gl.glTexCoord2f(u, v)
            gl.glVertex2f(2*u - 1, 2*v - 1)
        gl.glEnd()
        gl.glDisable(gl.GL_TEXTURE_2D)

    def label(self, value, x, y, color=INK, font=None):
        self.panel.blit((font or self.font).render(value, True, color), (x, y))

    def screenshot(self, path):
        raw = gl.glReadPixels(0, 0, WIDTH, HEIGHT, gl.GL_RGB, gl.GL_UNSIGNED_BYTE)
        pg.image.save(pg.image.frombytes(raw, (WIDTH, HEIGHT), "RGB", True), Path(path))

    def present(self, cap=FPS_CAP):
        pg.display.flip()
        self.clock.tick(cap)

    def close(self):
        pg.quit()
