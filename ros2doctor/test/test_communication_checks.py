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

from types import SimpleNamespace
from unittest.mock import MagicMock
from unittest.mock import patch
import warnings

import pytest

from rclpy.type_hash import TypeHash

from ros2doctor.api.daemon import DaemonCheck
from ros2doctor.api.environment import EnvironmentCheck
from ros2doctor.api.topic import TopicTypeCheck


def _run(check):
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always')
        result = check.check()
    return result, ' '.join(str(w.message) for w in caught)


@pytest.mark.parametrize('rmw, environment, errors, warning_count', [
    ('rmw_fastrtps_cpp', {}, 0, 0),
    ('rmw_fastrtps_cpp', {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}, 0, 0),
    ('rmw_fastrtps_cpp', {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}, 0, 1),
    ('rmw_fastrtps_cpp', {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'OFF'}, 0, 1),
    ('rmw_fastrtps_cpp', {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'localhost'}, 1, 0),
    ('rmw_fastrtps_cpp', {'ROS_STATIC_PEERS': '192.0.2.1'}, 0, 0),
    ('rmw_fastrtps_cpp', {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SYSTEM_DEFAULT',
                          'ROS_STATIC_PEERS': '192.0.2.1'}, 0, 1),
    ('rmw_fastrtps_cpp', {'ROS_DOMAIN_ID': '232'}, 0, 0),
    ('rmw_fastrtps_cpp', {'ROS_DOMAIN_ID': '233'}, 1, 0),
    ('rmw_fastrtps_cpp', {'ROS_DOMAIN_ID': '-1'}, 1, 0),
    ('rmw_fastrtps_cpp', {'ROS_DOMAIN_ID': 'abc'}, 1, 0),
    ('rmw_zenoh_cpp', {'ROS_DOMAIN_ID': '233'}, 0, 0),
    ('rmw_zenoh_cpp', {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}, 0, 0),
])
def test_environment_check(monkeypatch, rmw, environment, errors, warning_count):
    for name in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_DOMAIN_ID', 'ROS_STATIC_PEERS'):
        monkeypatch.delenv(name, raising=False)
    for name, value in environment.items():
        monkeypatch.setenv(name, value)
    with patch('ros2doctor.api.environment.get_rmw_implementation_identifier',
               return_value=rmw):
        result, _ = _run(EnvironmentCheck())
    assert (result.error, result.warning) == (errors, warning_count)


def _endpoint(name, topic_type, hash_value=b'\x01' * 32, version=1):
    return SimpleNamespace(
        node_name=name, node_namespace='/', topic_type=topic_type,
        topic_type_hash=TypeHash(version=version, value=hash_value))


@pytest.mark.parametrize('publisher, subscription, expected', [
    (_endpoint('pub', 'a/msg/A'), _endpoint('sub', 'a/msg/A'), None),
    (_endpoint('pub', 'a/msg/A'), _endpoint('sub', 'a/msg/B'),
     'a/msg/A (/pub); a/msg/B (/sub)'),
    (_endpoint('pub', 'a/msg/A'), _endpoint('sub', 'a/msg/A', b'\x02' * 32),
     'Different versions of a/msg/A'),
    (_endpoint('pub', 'a/msg/A'), _endpoint('sub', 'a/msg/A', b'\x00' * 32, -1), None),
])
def test_topic_type_check(publisher, subscription, expected):
    node = MagicMock()
    node.get_topic_names_and_types.return_value = [('/topic', [])]
    node.get_publishers_info_by_topic.return_value = [publisher]
    node.get_subscriptions_info_by_topic.return_value = [subscription]
    strategy = MagicMock()
    strategy.return_value.__enter__.return_value = node
    with patch('ros2doctor.api.topic.NodeStrategy', strategy):
        result, message = _run(TopicTypeCheck())
    assert result.error == (0 if expected is None else 1)
    assert (expected or '') in message


@pytest.mark.parametrize('connected, daemon_nodes, warning_count', [
    (False, [], 0),
    (True, [('talker', '/')], 0),
    (True, [], 1),
])
def test_daemon_check(connected, daemon_nodes, warning_count):
    daemon = MagicMock()
    daemon.return_value.__enter__.return_value.connected = connected
    daemon.return_value.__enter__.return_value.get_node_names_and_namespaces.return_value = \
        daemon_nodes
    direct = MagicMock()
    direct.return_value.__enter__.return_value.get_node_names_and_namespaces.return_value = [
        ('talker', '/'), ('_ros2cli_1', '/')]
    with patch('ros2doctor.api.daemon.is_security_enabled', return_value=False), \
            patch('ros2doctor.api.daemon.DaemonNode', daemon), \
            patch('ros2doctor.api.daemon.DirectNode', direct):
        result, message = _run(DaemonCheck())
    assert result.warning == warning_count
    assert ('/talker' in message) == bool(warning_count)
    assert '_ros2cli' not in message
