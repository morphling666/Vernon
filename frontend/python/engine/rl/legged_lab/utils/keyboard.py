# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
"""Keyboard controller for SE(2) control."""

import numpy as np
import weakref
from collections.abc import Callable
import torch
import carb
import omni
from legged_lab.envs.base.base_env import BaseEnv
from isaaclab.devices.device_base import DeviceBase


class Keyboard(DeviceBase):

    def __init__(self, env: BaseEnv):
        """Initialize the keyboard layer."""
        self.env = env
        # acquire omniverse interfaces
        self._appwindow = omni.appwindow.get_default_app_window()
        self._input = carb.input.acquire_input_interface()
        self._keyboard = self._appwindow.get_keyboard()
        # note: Use weakref on callbacks to ensure that this object can be deleted when its destructor is called
        self._keyboard_sub = self._input.subscribe_to_keyboard_events(
            self._keyboard,
            lambda event, *args, obj=weakref.proxy(self): obj.
            _on_keyboard_event(event, *args),
        )
        # bindings for keyboard to command
        self._create_key_bindings()
        # dictionary for additional callbacks
        self._additional_callbacks = dict()
        # movement speed
        self.forward_speed = 0.6
        self.lateral_speed = 0.5
        self.turn_speed = 0.5

    def __del__(self):
        """Release the keyboard interface."""
        self._input.unsubscribe_from_keyboard_events(self._keyboard,
                                                     self._keyboard_sub)
        self._keyboard_sub = None

    def __str__(self) -> str:
        """Returns: A string containing the information of joystick."""
        msg = f"Keyboard Controller for ManagerBasedRLEnv: {self.__class__.__name__}\n"
        return msg

    """
    Operations
    """

    def reset(self):
        pass

    def add_callback(self, key: str, func: Callable):
        pass

    def advance(self):
        pass

    """
    Internal helpers.
    """

    def _on_keyboard_event(self, event, *args, **kwargs):
        """Subscriber callback to when kit is updated.

        Reference:
            https://docs.omniverse.nvidia.com/dev-guide/latest/programmer_ref/input-devices/keyboard.html
        """
        # apply the command when pressed
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:
            if event.input.name in self._INPUT_KEY_MAPPING:
                if event.input.name == "R":
                    self.env.episode_length_buf = torch.ones_like(
                        self.env.episode_length_buf) * 1e6
                elif event.input.name == "W":
                    self.env.command_generator.command[:,
                                                       0] = self.forward_speed
                elif event.input.name == "S":
                    self.env.command_generator.command[:,
                                                       0] = -self.forward_speed
                elif event.input.name == "A":
                    self.env.command_generator.command[:,
                                                       1] = -self.lateral_speed
                elif event.input.name == "D":
                    self.env.command_generator.command[:,
                                                       1] = self.lateral_speed
                elif event.input.name == "Q":
                    self.env.command_generator.command[:, 3] = -self.turn_speed
                elif event.input.name == "E":
                    self.env.command_generator.command[:, 3] = self.turn_speed
        elif event.type == carb.input.KeyboardEventType.KEY_RELEASE:
            if event.input.name in self._INPUT_KEY_MAPPING:
                if event.input.name == "W" or event.input.name == "S":
                    self.env.command_generator.command[:, 0] = 0.0
                elif event.input.name == "A" or event.input.name == "D":
                    self.env.command_generator.command[:, 1] = 0.0
                elif event.input.name == "Q" or event.input.name == "E":
                    self.env.command_generator.command[:, 3] = 0.0

        # since no error, we are fine :)
        return True

    def _create_key_bindings(self):
        """Creates default key binding."""
        self._INPUT_KEY_MAPPING = {
            # movement commands
            "W": "forward",
            "S": "backward",
            "A": "left",
            "D": "right",
            "Q": "turn left",
            "E": "turn right",
            # reset command
            "R": "reset envs",
        }
