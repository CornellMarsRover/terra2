"""OpenGL drawings for the provisional two-lock practice fixture."""

import numpy as np
from OpenGL import GL as gl

from arm_sim_key import lock_markers, roll_frame

# DICT_4X4_50 pixels with a one-cell black border.
PATTERNS = (
    ('000000', '010110', '001010', '000110', '000100', '000000'),
    ('000000', '000000', '011110', '010010', '010100', '000000'),
    ('000000', '000110', '000110', '000100', '011010', '000000'),
    ('000000', '010010', '010010', '001000', '001100', '000000'),
    ('000000', '001010', '001000', '010010', '011100', '000000'),
    ('000000', '001110', '010010', '011000', '011010', '000000'),
    ('000000', '010010', '011100', '000100', '011100', '000000'),
    ('000000', '011000', '001000', '011110', '000100', '000000'),
    ('000000', '011110', '011100', '011010', '010100', '000000'),
)


def box(center, attitude, half):
    vertices = [center + attitude @ (np.array([x, y, z]) * half)
                for x, y, z in ((-1, -1, -1), (-1, 1, -1), (-1, 1, 1), (-1, -1, 1),
                                (1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1))]
    gl.glBegin(gl.GL_QUADS)
    for side in ((0, 1, 2, 3), (4, 7, 6, 5), (0, 4, 5, 1),
                 (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0)):
        for i in side:
            gl.glVertex3dv(vertices[i])
    gl.glEnd()


def disk(center, radius, color):
    gl.glColor3f(*color)
    gl.glBegin(gl.GL_TRIANGLE_FAN)
    gl.glVertex3dv(center)
    for angle in np.linspace(0., 2 * np.pi, 25):
        gl.glVertex3dv(center + [0., radius * np.cos(angle), radius * np.sin(angle)])
    gl.glEnd()


def tag(center, right, up, identifier):
    cell = .01 / 6.
    gl.glBegin(gl.GL_QUADS)
    # A quiet white margin keeps this small target readable against the fixture.
    gl.glColor3f(.96, .96, .96)
    for x, y in ((-4., 4.), (4., 4.), (4., -4.), (-4., -4.)):
        gl.glVertex3dv(center + cell * (x * right + y * up))
    gl.glEnd()
    normal = np.cross(right, up) * .0002
    gl.glBegin(gl.GL_QUADS)
    for row, bits in enumerate(PATTERNS[identifier]):
        for col, bit in enumerate(bits):
            color = .98 if bit == "1" else .025
            gl.glColor3f(color, color, color)
            for x, y in ((col-3, 3-row), (col-2, 3-row), (col-2, 2-row), (col-3, 2-row)):
                gl.glVertex3dv(center + normal + cell * (x * right + y * up))
    gl.glEnd()


def draw_key_task(task):
    f = task.fixture
    panel_center = f.panel_center + [.011, 0., 0.]
    gl.glColor3f(.32, .39, .43)
    box(panel_center, np.eye(3), [.008, .17, .105])
    gl.glColor3f(.21, .24, .26)
    for y in (-.125, .125):
        support = np.array([panel_center[0], panel_center[1] + y, (panel_center[2] - .105) / 2])
        box(support, np.eye(3), [.009, .009, support[2]])
    for dest in (False, True):
        center = f.lock(dest)
        disk(center + [.002, 0., 0.], .023, (.66, .71, .74))
        disk(center + [.001, 0., 0.], .014, (.18, .20, .21))
        disk(center, .0068, (.035, .045, .047))
        frame = roll_frame((f.destination_clock + task.lock_angle) if dest else 0.)
        gl.glColor3f(*((.29, .76, .44) if dest and task.turned else (.94, .66, .29)))
        box(center + [-.001, 0., 0.] + frame[:, 2] * .010, frame, [.001, .0013, .004])
        for identifier, position in lock_markers(f, dest):
            tag(position, np.array([0., -1., 0.]), np.array([0., 0., 1.]), identifier)
        color = ((.28, .74, .42) if task.turned else (.90, .62, .27)) if dest else (.27, .62, .82)
        gl.glColor3f(*color)
        box(center + [.001, 0., .055], np.eye(3), [.001, .022, .003])

    shaft = task.key_frame
    gl.glColor3f(.79, .73, .42)
    box(task.tip - .015 * shaft[:, 0], shaft, [.015, .004, .004])
    box(task.tip - .038 * shaft[:, 0], shaft, [.011, .010, .002])
    tag(task.tip + shaft @ [-.039, 0., .0023], shaft[:, 0], shaft[:, 1], 8)
    if task.tool_point is not None:
        jaws = task.tool_frame
        gap = .011 if task.held else .019
        gl.glColor3f(.81, .45, .26)
        box(task.tool_point - .004 * jaws[:, 0], jaws, [.005, .022, .008])
        for side in (-1, 1):
            box(task.tool_point + jaws @ [.011, side * gap, 0.], jaws, [.013, .004, .004])
