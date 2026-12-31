# Copyright 2020 Open Source Robotics Foundation, Inc.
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

import argparse

import pytest

from ros2cli.node.daemon import is_daemon_running
from ros2cli.node.daemon import shutdown_daemon
from ros2cli.node.daemon import spawn_daemon
from ros2cli.node.strategy import NodeStrategy


@pytest.fixture
def enforce_no_daemon_is_running():
    if is_daemon_running(args=[]):
        assert shutdown_daemon(args=[], timeout=5.0)
    yield


@pytest.fixture
def enforce_daemon_is_running():
    if not is_daemon_running(args=[]):
        assert spawn_daemon(args=[], timeout=5.0)
    yield


def test_with_daemon_running(enforce_daemon_is_running):
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is not None
        assert node._direct_node is None
        # force direct node instantiation
        direct = node.direct_node
        assert direct is not None


def test_with_daemon_spawn(enforce_no_daemon_is_running):
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is None
        assert node._direct_node is not None
    # Daemon should be spawned by NodeStrategy call above
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is not None
        assert node._direct_node is None


def test_with_no_daemon_running(enforce_no_daemon_is_running):
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is None
        assert node._direct_node is not None


def test_enforce_no_daemon(enforce_daemon_is_running):
    args = argparse.Namespace(no_daemon=True)
    with NodeStrategy(args=args) as node:
        assert node._daemon_node is None
        assert node._direct_node is not None


def test_daemon_with_other_rmw(enforce_daemon_is_running, monkeypatch, capsys):
    monkeypatch.setattr(
        'ros2cli.node.daemon.rclpy.get_rmw_implementation_identifier',
        lambda: 'rmw_other_cpp')
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is None
        assert node._direct_node is not None
    assert 'rmw_other_cpp' in capsys.readouterr().err


def test_daemon_with_other_environment(enforce_daemon_is_running, monkeypatch, capsys):
    monkeypatch.setattr('ros2cli.node.daemon._shown_warnings', set())
    monkeypatch.setenv('ROS_STATIC_PEERS', '192.0.2.1')
    for _ in range(2):
        with NodeStrategy(args=[]) as node:
            assert node._daemon_node is None
            assert node._direct_node is not None
    # The warning is only shown once, and does not include the value
    err = capsys.readouterr().err
    assert err.count('ROS_STATIC_PEERS changed') == 1
    assert '192.0.2.1' not in err


def test_daemon_stops_before_environment_check(enforce_daemon_is_running, monkeypatch):
    def refuse(self):
        raise ConnectionRefusedError
    monkeypatch.setattr(
        'ros2cli.node.daemon.DaemonNode.rmw_implementation', property(refuse))
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is None
        assert node._direct_node is not None


def test_daemon_from_older_version(enforce_daemon_is_running, monkeypatch):
    monkeypatch.setattr(
        'ros2cli.node.daemon.DaemonNode.rmw_implementation', None)
    monkeypatch.setattr(
        'ros2cli.node.daemon.DaemonNode.discovery_environment', None)
    monkeypatch.setenv('ROS_STATIC_PEERS', '192.0.2.1')
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is not None


@pytest.fixture
def security_enabled(monkeypatch):
    # Without a keystore, rcl in Permissive mode falls back to an unsecured
    # node, so no security artifacts are needed here.
    monkeypatch.setenv('ROS_SECURITY_ENABLE', 'true')
    monkeypatch.setenv('ROS_SECURITY_STRATEGY', 'Permissive')
    monkeypatch.delenv('ROS_SECURITY_KEYSTORE', raising=False)
    monkeypatch.delenv('ROS_SECURITY_ENCLAVE_OVERRIDE', raising=False)
    yield


def test_security_enabled_does_not_use_daemon(enforce_daemon_is_running, security_enabled):
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is None
        assert node._direct_node is not None


def test_security_enabled_does_not_spawn_daemon(enforce_no_daemon_is_running, security_enabled):
    with NodeStrategy(args=[]) as node:
        assert node._daemon_node is None
        assert node._direct_node is not None
    assert not is_daemon_running(args=[])
