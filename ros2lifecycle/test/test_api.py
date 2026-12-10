# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import time

import pytest

import rclpy

from ros2lifecycle.api import call_change_states
from ros2lifecycle.api import call_get_available_transitions
from ros2lifecycle.api import call_get_states


@pytest.fixture
def node():
    rclpy.init()
    node = rclpy.create_node('test_ros2lifecycle_api')
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('call', [
    lambda node: call_get_states(
        node=node, node_names=['/no_such_node'], timeout=0.5),
    lambda node: call_get_available_transitions(
        node=node, states={'/no_such_node': None}, timeout=0.5),
    lambda node: call_change_states(
        node=node, transitions={'/no_such_node': None}, timeout=0.5),
])
def test_timeout_waiting_for_service(node, call):
    start = time.monotonic()
    with pytest.raises(RuntimeError, match='Timed out waiting for'):
        call(node)
    assert time.monotonic() - start < 5.0
