# Copyright (c) 2026  Carnegie Mellon University
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
"""Test the speed with which cabot_ui_manager starts"""

import importlib.util
import os
import threading
import time
import unittest
from unittest.mock import Mock

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from cabot_ui.cabot_rclpy_util import CaBotRclpyUtil

SAVED = "persistent.max_velocity"


class TestSpeedMenu(unittest.TestCase):
    """Test class"""
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location("cabot_ui_manager", os.path.join("scripts", "cabot_ui_manager.py"))
        cls.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.module)
        rclpy.init()
        cls.server = Node("parameter_server")
        cls.server.declare_parameter(SAVED, 0.5)
        cls.executor = MultiThreadedExecutor()
        cls.executor.add_node(cls.server)
        threading.Thread(target=cls.executor.spin, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        rclpy.shutdown()

    def start(self, saved, **parameters):
        """speed of the menu 2 seconds after the start, when the saved speed has arrived"""
        self.server.set_parameters([Parameter(SAVED, value=saved)])
        parameters["menu_file"] = os.path.join("config", "menu.yaml")
        node = Node("cabot_ui_manager", parameter_overrides=[Parameter(name, value=value) for name, value in parameters.items()])
        self.addCleanup(node.destroy_node)  # its last speed must not reach the menu of the next test
        CaBotRclpyUtil.initialize(node).node = node
        self.executor.add_node(node)
        manager = Mock(_node=node, _logger=node.get_logger())
        self.module.CabotUIManager.create_menu(manager)
        time.sleep(2)
        return manager.speed_menu

    def test_init_speed(self):
        """init_speed comes before the saved speed"""
        self.assertAlmostEqual(self.start(0.4, init_speed=0.6, max_speed=1.0).value, 0.6, places=5)

    def test_init_speed_above_max_speed(self):
        self.assertAlmostEqual(self.start(0.4, init_speed=0.9, max_speed=0.7).value, 0.7, places=5)

    def test_saved_speed(self):
        """without init_speed, the last speed is restored"""
        self.assertAlmostEqual(self.start(0.6, max_speed=1.0).value, 0.6, places=5)

    def test_saved_speed_above_max_speed(self):
        menu = self.start(0.9, max_speed=0.7)
        self.assertAlmostEqual(menu.value, 0.7, places=5)
        self.assertAlmostEqual(menu.prev(), 0.7, places=5)

    def test_max_speed_below_default(self):
        self.assertAlmostEqual(self.start(0.9, max_speed=0.3).value, 0.3, places=5)

    def test_whole_numbers(self):
        """1 arrives as an integer"""
        self.assertAlmostEqual(self.start(0.4, init_speed=1, max_speed=1).value, 1.0, places=5)

    def test_empty_parameters(self):
        self.assertAlmostEqual(self.start(0.6, init_speed="", max_speed="").value, 0.6, places=5)
