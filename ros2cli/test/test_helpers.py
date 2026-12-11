# Copyright 2026 Sony Corporation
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

import os
from unittest.mock import patch

import pytest

import ros2cli.helpers


def test_get_ros_domain_id():
    with patch.dict(os.environ, {}, clear=True):
        assert ros2cli.helpers.get_ros_domain_id() == 0
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': ''}):
        assert ros2cli.helpers.get_ros_domain_id() == 0
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': '42'}):
        assert ros2cli.helpers.get_ros_domain_id() == 42
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': 'abc'}):
        with pytest.raises(ValueError):
            ros2cli.helpers.get_ros_domain_id()


def test_daemon_port():
    from ros2cli.daemon import get_port
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': ''}):
        assert get_port() == 11511
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': '42'}):
        assert get_port() == 11553
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': 'abc'}):
        with pytest.raises(RuntimeError, match='ROS_DOMAIN_ID must be an integer'):
            get_port()
