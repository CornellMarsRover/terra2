"""Desktop viewport for the CAD visuals, independent of ROS and Gazebo."""

from ctypes import c_void_p
from pathlib import Path
from time import perf_counter
import numpy as np
import pygame as pg
from OpenGL import GL as gl
from OpenGL.raw.GL.VERSION.GL_1_0 import glReadPixels as read_pixels
from OpenGL.GLU import gluLookAt, gluPerspective
from arm_sim_camera import (
    BOARD_X, BOARD_Y, BOARD_Z, BUTTON_Z, BUTTON_START, BUTTON_TRAVEL, BUTTON_CONTACT_RADIUS,
    MARKERS, MARKER_SIZE, fit_feed,
)


WIDTH, HEIGHT, SIDEBAR = 1100, 660, 328
VIEW = WIDTH - SIDEBAR
PANEL = (234, 233, 227)
INK = (26, 34, 38)
MUTED = (76, 87, 88)
TEAL = (11, 97, 89)
AXES = ((0.92, 0.30, 0.20), (0.40, 0.78, 0.36), (0.29, 0.62, 0.97))
SLIDER_Y = 235
SLIDER_ROW = 35
SLIDER_START, SLIDER_WIDTH = 53, 188
FPS_CAP = 60
CLUTCH_BUTTON = (24, 76, 130, 23)
ASSIST_BUTTON = (162, 76, 142, 23)
UPRIGHT_BUTTON = (24, 452, 280, 23)
KEY_APPROACH_BUTTON = (24, 596, 96, 23)
KEY_RETRACT_BUTTON = (125, 596, 94, 23)
KEY_INSERT_BUTTON = (224, 596, 80, 23)
FEED_RECT = (16, 16, 320, 240)
FEED_HZ = 15


class View:
    def __init__(self, model, skeleton=False, camera=None, camera_link=4, show_camera=True,
                 key_task=None, camera_size=FEED_RECT[2:], *, gripper_camera_occlusion=False,
                 camera_label=None, camera_near=.015):
        pg.init()
        pg.display.set_mode((WIDTH, HEIGHT), pg.OPENGL | pg.DOUBLEBUF)
        pg.display.set_caption("Terra | 0596 Arm")
        self.clock = pg.time.Clock()
        self.font = pg.font.SysFont("Segoe UI", 15)
        self.small = pg.font.SysFont("Segoe UI", 13)
        self.heading = pg.font.SysFont("Segoe UI", 29, bold=True)
        self.mono = pg.font.SysFont("Consolas", 18)
        self.panel = pg.Surface((SIDEBAR, HEIGHT))
        self.texture = self.make_texture(self.panel)
        self.camera = camera
        self.camera_size = camera_size
        self.camera_near = camera_near
        self.feed_rect = fit_feed(FEED_RECT, camera_size)
        self.key_task = key_task
        self.camera_link = camera_link
        self.show_camera = show_camera
        self.gripper_camera_occlusion = gripper_camera_occlusion
        self.yaw_center = model.offsets[0, :2]
        caption = pg.Surface((FEED_RECT[2], 24))
        caption.fill((23, 30, 36))
        if camera_label is None:
            camera_label = ("Arm camera · CAD occlusion" if gripper_camera_occlusion
                            else "Arm camera · Practice view")
        caption.blit(self.font.render(camera_label + " · C hides", True, (225, 235, 234)), (8, 2))
        self.feed_caption = self.make_texture(caption)
        gl.glEnable(gl.GL_NORMALIZE)
        gl.glEnable(gl.GL_COLOR_MATERIAL)
        gl.glLightfv(gl.GL_LIGHT0, gl.GL_AMBIENT, (0.37, 0.37, 0.40, 1))
        gl.glLightfv(gl.GL_LIGHT0, gl.GL_DIFFUSE, (0.85, 0.82, 0.75, 1))
        gl.glClearColor(0.091, 0.120, 0.141, 1)
        self.azimuth, self.elevation, self.distance = 100.0, 25.0, 1.55
        self.meshes = [] if skeleton else [
            (visual, *self.upload(visual.path)) for visual in model.visuals
        ]
        self.panel_key = None
        self.panel_next = 0.
        self.feed_texture = self.feed_fbo = self.feed_depth = self.feed_pbo = None
        self.pending_camera = None
        self.feed_rendered = False
        self.next_feed = 0.
        if camera:
            self.init_feed()

    @staticmethod
    def make_texture(surface):
        texture = gl.glGenTextures(1)
        gl.glBindTexture(gl.GL_TEXTURE_2D, texture)
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MIN_FILTER, gl.GL_NEAREST)
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MAG_FILTER, gl.GL_NEAREST)
        gl.glTexImage2D(
            gl.GL_TEXTURE_2D, 0, gl.GL_RGBA, *surface.get_size(), 0,
            gl.GL_RGBA, gl.GL_UNSIGNED_BYTE, pg.image.tobytes(surface, "RGBA", True),
        )
        return texture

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
        corners = facets["vertex"].reshape(-1, 3)
        lowest, highest = corners.min(axis=0), corners.max(axis=0)
        center = (lowest + highest) / 2
        radius = np.linalg.norm(highest - center)
        return buffer, len(facets) * 3, center, radius

    def orbit(self, dx, dy):
        self.azimuth -= dx * 0.35
        self.elevation = float(np.clip(self.elevation + dy * 0.28, -12, 85))

    def zoom(self, wheel):
        self.distance = float(np.clip(self.distance * 0.90**wheel, 0.55, 4.0))

    def init_feed(self):
        width, height = self.camera_size
        self.feed_texture = self.make_texture(pg.Surface((width, height)))
        self.feed_depth = gl.glGenRenderbuffers(1)
        gl.glBindRenderbuffer(gl.GL_RENDERBUFFER, self.feed_depth)
        gl.glRenderbufferStorage(gl.GL_RENDERBUFFER, gl.GL_DEPTH_COMPONENT24, width, height)
        self.feed_fbo = gl.glGenFramebuffers(1)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.feed_fbo)
        gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0,
                                  gl.GL_TEXTURE_2D, self.feed_texture, 0)
        gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT,
                                     gl.GL_RENDERBUFFER, self.feed_depth)
        ready = gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        if ready != gl.GL_FRAMEBUFFER_COMPLETE:
            raise RuntimeError(f"Camera framebuffer incomplete ({ready})")
        if gl.glFenceSync and gl.glClientWaitSync:
            self.feed_pbo = gl.glGenBuffers(1)
            gl.glBindBuffer(gl.GL_PIXEL_PACK_BUFFER, self.feed_pbo)
            gl.glBufferData(gl.GL_PIXEL_PACK_BUFFER, width * height * 3, None, gl.GL_STREAM_READ)
            gl.glBindBuffer(gl.GL_PIXEL_PACK_BUFFER, 0)

    def draw_scene(self, links, point, attitude, target, capture=False, estimated_camera=None):
        packet = self.poll_camera()
        lens, camera_frame = self.camera.pose(links[self.camera_link]) if self.camera else (None, None)
        now = perf_counter()
        if self.camera and (capture or self.show_camera and now >= self.next_feed):
            self.draw_feed(links, point, lens, camera_frame)
            self.next_feed = now + 1 / FEED_HZ
            if capture and self.pending_camera is None:
                new_packet = self.capture_camera(now, lens, camera_frame, estimated_camera)
                if new_packet is not None:
                    packet = new_packet
        gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
        azimuth, elevation = np.deg2rad((self.azimuth, self.elevation))
        center = np.array([0.13, 0, 0.38])
        eye = center + self.distance * np.array([
            np.cos(azimuth) * np.cos(elevation),
            np.sin(azimuth) * np.cos(elevation), np.sin(elevation),
        ])
        self.set_view((0, 0, VIEW, HEIGHT), 42, eye, center, (0, 0, 1))
        self.draw_world(links, point)
        if self.camera:
            self.camera_outline(lens, camera_frame)
        self.draw_axes(point, attitude, target)
        if self.feed_rendered and self.show_camera:
            self.draw_texture(self.feed_texture, self.feed_rect)
            x, y, width, height = self.feed_rect
            self.draw_texture(self.feed_caption, (x, y + height, width, 24))
        return packet

    def capture_camera(self, stamp, lens, frame, estimated_camera):
        width, height = self.camera_size
        gl.glBindFramebuffer(gl.GL_READ_FRAMEBUFFER, self.feed_fbo)
        try:
            if self.feed_pbo:
                gl.glBindBuffer(gl.GL_PIXEL_PACK_BUFFER, self.feed_pbo)
                try:
                    read_pixels(0, 0, width, height, gl.GL_RGB, gl.GL_UNSIGNED_BYTE, c_void_p(0))
                    fence = gl.glFenceSync(gl.GL_SYNC_GPU_COMMANDS_COMPLETE, 0)
                    self.pending_camera = fence, stamp, lens, frame, estimated_camera
                finally:
                    gl.glBindBuffer(gl.GL_PIXEL_PACK_BUFFER, 0)
                return None
            raw = gl.glReadPixels(0, 0, width, height, gl.GL_RGB, gl.GL_UNSIGNED_BYTE)
            return self.camera_packet(raw, stamp, lens, frame, estimated_camera)
        finally:
            gl.glBindFramebuffer(gl.GL_READ_FRAMEBUFFER, 0)

    def poll_camera(self):
        if self.pending_camera is None:
            return None
        fence, stamp, lens, frame, estimated_camera = self.pending_camera
        result = gl.glClientWaitSync(fence, gl.GL_SYNC_FLUSH_COMMANDS_BIT, 0)
        if result == gl.GL_TIMEOUT_EXPIRED:
            return None
        gl.glDeleteSync(fence)
        self.pending_camera = None
        if result == gl.GL_WAIT_FAILED:
            raise RuntimeError("Camera GPU readback failed")
        gl.glBindBuffer(gl.GL_PIXEL_PACK_BUFFER, self.feed_pbo)
        try:
            width, height = self.camera_size
            raw = gl.glGetBufferSubData(gl.GL_PIXEL_PACK_BUFFER, 0, width * height * 3)
        finally:
            gl.glBindBuffer(gl.GL_PIXEL_PACK_BUFFER, 0)
        return self.camera_packet(raw, stamp, lens, frame, estimated_camera)

    def camera_packet(self, raw, stamp, lens, frame, estimated_camera):
        width, height = self.camera_size
        pixels = np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 3)[::-1].tobytes()
        packet = stamp, pixels, lens, frame
        return packet if estimated_camera is None else (*packet, estimated_camera)

    @staticmethod
    def set_view(rect, fov, eye, aim, up, near=.015, horizontal_fov=None):
        gl.glViewport(*rect)
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glMatrixMode(gl.GL_PROJECTION)
        gl.glLoadIdentity()
        if horizontal_fov is None:
            gluPerspective(fov, rect[2] / rect[3], near, 15)
        else:
            right = near * np.tan(np.deg2rad(horizontal_fov) / 2)
            top = near * np.tan(np.deg2rad(fov) / 2)
            gl.glFrustum(-right, right, -top, top, near, 15)
        gl.glMatrixMode(gl.GL_MODELVIEW)
        gl.glLoadIdentity()
        gluLookAt(*eye, *aim, *up)

    def draw_feed(self, links, point, lens, frame):
        forward, up = frame[:, 0], frame[:, 2]
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.feed_fbo)
        try:
            gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
            self.set_view((0, 0, *self.camera_size), self.camera.fov, lens, lens + forward, up,
                          near=self.camera_near, horizontal_fov=self.camera.horizontal_fov)
            self.draw_world(links, point, (lens, forward))
        finally:
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        gl.glDisable(gl.GL_DEPTH_TEST)
        self.feed_rendered = True

    def draw_world(self, links, point, camera=None):
        gl.glLightfv(gl.GL_LIGHT0, gl.GL_POSITION, (-0.3, -0.7, 1.6, 0))
        if self.key_task:
            from arm_sim_key_view import draw_key_task

            draw_key_task(self.key_task)
        else:
            self.draw_board(point)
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
            for visual, buffer, count, center, radius in self.meshes:
                pose = links[visual.link] @ visual.transform
                if camera is not None:
                    # Keep existing vision exercises on their original camera model.
                    if not self.gripper_camera_occlusion and visual.path.name == "arm_0610_gripper.stl":
                        continue
                    lens, forward = camera
                    world_center = pose[:3, :3] @ center + pose[:3, 3]
                    world_radius = radius * np.linalg.norm(visual.transform[:3, :3], axis=0).max()
                    if (world_center - lens) @ forward + world_radius < self.camera_near:
                        continue
                gl.glPushMatrix()
                gl.glMultMatrixf(np.ascontiguousarray(pose.T, dtype=np.float32))
                default_color = (0.50, 0.58, 0.62) if visual.link in (0, 3, 6) else (0.74, 0.28, 0.19)
                gl.glColor3f(*(visual.color or default_color))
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
            gl.glLineWidth(1)

    @staticmethod
    def camera_outline(lens, frame):
        corners = [
            lens + frame @ np.array([0, y, z])
            for y, z in ((-.024, -.018), (.024, -.018), (.024, .018), (-.024, .018))
        ]
        gl.glColor3f(.35, .82, .73)
        gl.glLineWidth(2)
        gl.glBegin(gl.GL_LINE_LOOP)
        for corner in corners:
            gl.glVertex3dv(corner)
        gl.glEnd()
        gl.glBegin(gl.GL_LINES)
        gl.glVertex3dv(lens)
        gl.glVertex3dv(lens + frame[:, 0] * .11)
        gl.glEnd()
        gl.glLineWidth(1)

    @staticmethod
    def draw_board(point):
        def rect(x, y0, y1, z0, z1):
            for y, z in ((y0, z0), (y1, z0), (y1, z1), (y0, z1)):
                gl.glVertex3f(x, BOARD_Y + y, z)

        button_z = BUTTON_Z
        over_button = np.hypot(point[1] - BOARD_Y, point[2] - button_z) < BUTTON_CONTACT_RADIUS
        travel = np.clip(point[0] - BUTTON_START, 0., BUTTON_TRAVEL) if over_button else 0.
        # Give the simulated pushbutton visible travel without changing CAD collision geometry.
        for depth, radius, color in (
            (.008, .072, (.24, .28, .30)),
            (.022 - travel, .064, (.90, .23, .14) if travel < .008 else (.57, .13, .08)),
        ):
            # Draw discs first. The backplate is behind both faces and depth testing
            # preserves the front surfaces when it is drawn below.
            gl.glColor3f(*color)
            gl.glBegin(gl.GL_TRIANGLE_FAN)
            gl.glVertex3f(BOARD_X - depth, BOARD_Y, button_z)
            for angle in np.linspace(0., 2 * np.pi, 33):
                gl.glVertex3f(BOARD_X - depth, BOARD_Y + radius * np.cos(angle),
                              button_z + radius * np.sin(angle))
            gl.glEnd()

        gl.glBegin(gl.GL_QUADS)
        gl.glColor3f(.33, .40, .41)
        for center in (-.174, .174):
            rect(BOARD_X, center - .013, center + .013, 0, BOARD_Z)
        rect(BOARD_X, -.206, .206, BOARD_Z - .21, BOARD_Z + .085)
        gl.glColor3f(.82, .84, .82)
        rect(BOARD_X - .002, -.199, .199, BOARD_Z - .203, BOARD_Z + .078)
        cell = MARKER_SIZE / 6
        for tag_id, center, height, depth, cells in MARKERS:
            z = BOARD_Z + height
            depth -= travel if tag_id == 42 else 0.
            if tag_id == 42:
                gl.glColor3f(.94, .93, .90)
                rect(BOARD_X - depth + .001, -.044, .044, z - .044, z + .044)
            for row, bits in enumerate(cells):
                top = z + MARKER_SIZE / 2 - row * cell
                for col, bit in enumerate(bits):
                    left = center + MARKER_SIZE / 2 - col * cell
                    level = 0.96 if bit == "1" else 0.035
                    gl.glColor3f(level, level, level)
                    rect(BOARD_X - depth, left - cell, left, top - cell, top)
        gl.glEnd()

    @staticmethod
    def draw_axes(point, attitude, target):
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

    def draw_panel(self, angles, point, rpy, mode, step, status, gamepad_status="",
                   clutch=False, assist=False, target_label="", moving_upright=False, presses=0, shoulder_readout="", key_tag_cue="",
                   current_sample=None, haptics_on=True, haptic_level=(0., 0.), rumble_supported=None, advanced_status=""):
        task = self.key_task
        score = () if task is None else (task.grasped, task.extracted, task.seated, task.turned,
                                          task.insertion_attempts, task.held)
        current_values = () if current_sample is None else tuple(zip(current_sample.iq.round(1),
                                                                         current_sample.residual.round(1)))
        key = (tuple(angles.round(1)), tuple(point.round(4)), tuple(rpy.round(1)), mode,
               step, status, gamepad_status, clutch, assist, target_label, moving_upright, presses, shoulder_readout, score, key_tag_cue, current_values, haptics_on, tuple(np.round(haptic_level, 1)), rumble_supported, advanced_status)
        now = perf_counter()
        feedback_changed = self.panel_key is None or key[3:] != self.panel_key[3:]
        if feedback_changed or key != self.panel_key and now >= self.panel_next:
            self.panel_key = key
            self.panel_next = now + 1. / 20
            self.panel.fill(PANEL)
            label = self.label
            label("CORNELL MARS ROVER", 24, 24, MUTED)
            haptic_text = "Haptic unsupported" if rumble_supported is False else ("Haptic on [H]" if haptics_on else "Haptic off [H]")
            label(haptic_text, 204, 24, TEAL if haptics_on else MUTED, self.small)
            label("Key Transfer" if task else "0596 Arm", 24, 42, INK, self.heading)
            for box, enabled, title in (
                (CLUTCH_BUTTON, clutch, "Clutch 10× (R1)" if clutch else "Clutch off (R1)"),
                (ASSIST_BUTTON, task.held if task else assist,
                 "Release key (G)" if task and task.held else "Grasp key (G)" if task else
                 "Assist on (V)" if assist else "Assist off (V)"),
            ):
                pg.draw.rect(self.panel, TEAL if enabled else (213, 221, 214), box, border_radius=4)
                label(title, box[0] + 9, box[1] + 1, PANEL if enabled else INK)
            label("Tool pose" if advanced_status else "Tool pose / arm base", 24, 100, TEAL)
            label(advanced_status, 111, 100, TEAL, self.small)
            label("        X        Y        Z", 23, 124, MUTED, self.mono)
            label(f"mm {point[0]*1000:8.1f} {point[1]*1000:8.1f} {point[2]*1000:8.1f}", 18, 145, INK, self.mono)
            label(f"RPY   {rpy[0]:7.1f} {rpy[1]:7.1f} {rpy[2]:7.1f}°", 20, 170, INK, self.mono)
            if gamepad_status and task:
                label(gamepad_status, 24, 194, TEAL)
            if gamepad_status and not task:
                x, y = point[:2] - self.yaw_center
                label(f"J1 polar     r {np.hypot(x, y)*1000:.1f} mm     θ {np.degrees(np.arctan2(y, x)):.1f}°",
                      24, 194, MUTED)
                pg.draw.line(self.panel, (180, 187, 180), (24, 213), (304, 213))
            elif not gamepad_status:
                pg.draw.line(self.panel, (180, 187, 180), (24, 199), (304, 199))
            label("Joint angles  /  virtual motor current", 24, 218 if gamepad_status else 209, TEAL)
            for i, angle in enumerate(angles):
                y = SLIDER_Y + SLIDER_ROW * i
                limit = 90 if i == 1 else 180
                knob = SLIDER_START + int((angle / limit + 1) * SLIDER_WIDTH / 2)
                label(f"J{i+1}" + ("*" if i == 0 else ""), 24, y + 2)
                pg.draw.line(self.panel, (161, 177, 170), (SLIDER_START, y + 12),
                             (SLIDER_START + SLIDER_WIDTH, y + 12), 2)
                pg.draw.circle(self.panel, TEAL, (knob, y + 12), 5)
                if current_values:
                    measured, excess = current_values[i]
                    color = (169, 88, 40) if abs(excess) >= .2 else MUTED
                    label(f"Iq {measured:+.1f} A   residual {excess:+.1f} A", 53, y + 21, color, self.small)
                    pg.draw.rect(self.panel, (213, 221, 214), (245, y + 26, 58, 5), border_radius=2)
                    pg.draw.rect(self.panel, color, (245, y + 26, int(58 * min(1., abs(excess) / 1.6)), 5), border_radius=2)
                else:
                    label("Current unavailable", 53, y + 21, MUTED, self.small)
                label(f"{angle:6.1f}°", 246, y + 1, INK, self.mono)
            pg.draw.rect(self.panel, TEAL if moving_upright else (213, 221, 214),
                         UPRIGHT_BUTTON, border_radius=4)
            label("Stop upright move" if moving_upright else "Stand upright",
                  33, 453, PANEL if moving_upright else INK)
            if assist:
                select_status = f"Assist · {target_label}" if target_label else "Assist · select a target"
                label(select_status, 24, 478, TEAL)
            else:
                label(f"{mode}  ·  {step}{' / 10' if clutch else ''}", 24, 478, TEAL)
            if task:
                stages = "   ".join(f"{label_name} {'✓' if done else '○'}" for label_name, done in
                                    zip(("Grip", "Pull", "Seat", "Turn"), score[:4], strict=True))
                label(stages + f"   Tries {task.insertion_attempts}", 24, 505, TEAL)
                if gamepad_status:
                    label("L stick lateral / height    R stick depth / roll", 24, 529)
                    label("Cross grip    R1 clutch    R reset", 24, 553)
                else:
                    label("Arrows lateral / height    PgUp / PgDn depth", 24, 529)
                    label("Q/E roll    G grip    Shift finer    R reset", 24, 553)
                label("Triangle approach  Hold Circle  Square depth" if gamepad_status else
                      "P approach    Hold B retract    I depth only", 24, 576, MUTED)
                for box, enabled, title in (
                    (KEY_APPROACH_BUTTON, status == "Pre-insert moving", "Approach"),
                    (KEY_RETRACT_BUTTON, status == "Retract moving", "Hold retract"),
                    (KEY_INSERT_BUTTON, mode.startswith("Insertion"), "Depth only"),
                ):
                    pg.draw.rect(self.panel, TEAL if enabled else (213, 221, 214), box, border_radius=4)
                    label(title, box[0] + 5, box[1] + 1, PANEL if enabled else INK)
                label(status, 24, 620, INK)
                label(key_tag_cue, 24, 640, MUTED)
            else:
                label("← → X    ↑ ↓ Y    PgUp / PgDn Z", 24, 505)
                label("Tab pose mode    Shift finer    Home CAD zero", 24, 529)
                if gamepad_status:
                    label("Left stick   ← → θ orbit   ↑ ↓ height", 24, 553)
                    label("Right stick  ← → J4 roll   ↑ ↓ radius", 24, 575)
                    label(gamepad_status, 24, 605, TEAL)
                    label(status, 24, 629, INK)
                else:
                    label("Right drag orbit    Scroll zoom", 24, 553)
                    label(status, 24, 590, INK)
                if self.camera:
                    caption = shoulder_readout or "C toggles feed"
                    label(f"{caption}   ·   Presses {presses}", 24, 572 if not gamepad_status else 589, MUTED)
            gl.glBindTexture(gl.GL_TEXTURE_2D, self.texture)
            gl.glTexSubImage2D(
                gl.GL_TEXTURE_2D, 0, 0, 0, SIDEBAR, HEIGHT, gl.GL_RGBA,
                gl.GL_UNSIGNED_BYTE, pg.image.tobytes(self.panel, "RGBA", True),
            )
        self.draw_texture(self.texture, (VIEW, 0, SIDEBAR, HEIGHT))

    @staticmethod
    def draw_texture(texture, rect):
        gl.glViewport(*rect)
        gl.glMatrixMode(gl.GL_PROJECTION)
        gl.glLoadIdentity()
        gl.glMatrixMode(gl.GL_MODELVIEW)
        gl.glLoadIdentity()
        gl.glColor3f(1, 1, 1)
        gl.glEnable(gl.GL_TEXTURE_2D)
        gl.glBindTexture(gl.GL_TEXTURE_2D, texture)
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
        if self.pending_camera:
            gl.glDeleteSync(self.pending_camera[0])
        pg.quit()
