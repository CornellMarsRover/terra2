"""Read the SDL gamepad mapping shared by USB and Bluetooth DualShock 4."""

import numpy as np
import pygame as pg
from pygame._sdl2 import controller
from arm_sim_control import stick_response


class Gamepad:
    def __init__(self):
        controller.init()
        self.device = None
        self.armed = False
        self.right_bumper = False
        self.grip_button = True
        self.key_previous = (True, True, True)
        self.key_armed = False
        self.find()

    def find(self):
        if self.device is not None and self.device.attached():
            return
        if self.device is not None:
            self.device.quit()
        self.device = None
        self.armed = False
        for index in range(controller.get_count()):
            if controller.is_controller(index):
                self.device = controller.Controller(index)
                break

    def grip_pressed(self, focused):
        if not focused or not self.armed or self.device is None or not self.device.attached():
            self.grip_button = True
            return False
        pressed = bool(self.device.get_button(pg.CONTROLLER_BUTTON_A))
        rising = pressed and not self.grip_button
        self.grip_button = pressed
        return rising

    def key_controls(self, focused):
        if not focused or not self.armed or self.device is None or not self.device.attached():
            self.key_armed = False
            return False, False, False
        buttons = tuple(bool(self.device.get_button(button)) for button in
                        (pg.CONTROLLER_BUTTON_Y, pg.CONTROLLER_BUTTON_B, pg.CONTROLLER_BUTTON_X))
        if not self.key_armed:
            self.key_armed = not any(buttons)
            self.key_previous = buttons
            return False, False, False
        approach, _, insertion = (pressed and not previous for pressed, previous in
                                  zip(buttons, self.key_previous, strict=True))
        self.key_previous = buttons
        return approach, buttons[1], insertion

    @staticmethod
    def deadzone(raw):
        value = float(np.clip(raw / 32767, -1, 1))
        deadzone = 0.16
        value = np.sign(value) * max(0., (abs(value) - deadzone) / (1 - deadzone))
        return stick_response(value)

    def read(self, focused):
        if self.device is None or not self.device.attached():
            self.find()
        if self.device is None:
            return "Connect a PS4 controller", None, False
        if not focused:
            self.armed = False
            return "Controller paused · focus the window", None, False
        axis = self.device.get_axis
        button = self.device.get_button
        # SDL increases to the right and down, so stick-right turns clockwise
        # viewed from above and stick-up increases height or radius.
        radial = -self.deadzone(axis(pg.CONTROLLER_AXIS_RIGHTY))
        azimuth = -self.deadzone(axis(pg.CONTROLLER_AXIS_LEFTX))
        vertical = -self.deadzone(axis(pg.CONTROLLER_AXIS_LEFTY))
        j4 = self.deadzone(axis(pg.CONTROLLER_AXIS_RIGHTX))
        up = int(button(pg.CONTROLLER_BUTTON_DPAD_UP))
        down = int(button(pg.CONTROLLER_BUTTON_DPAD_DOWN))
        right = int(button(pg.CONTROLLER_BUTTON_DPAD_RIGHT))
        left = int(button(pg.CONTROLLER_BUTTON_DPAD_LEFT))
        bumper = bool(button(pg.CONTROLLER_BUTTON_RIGHTSHOULDER))
        clutch_toggle = bumper and not self.right_bumper
        self.right_bumper = bumper
        if up or down:
            vertical = up - down
        if right or left:
            j4 = right - left
        jog = np.array([radial, azimuth, vertical])
        moving = jog.any() or j4 != 0
        if not self.armed:
            self.armed = not (moving or up or down or right or left or bumper)
            return "Center sticks and release buttons", None, False
        if not moving:
            return "PS4 controller ready", None, clutch_toggle
        return "PS4 controller ready", (jog, j4), clutch_toggle
