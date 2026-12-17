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

import inspect
import io
import os
from unittest.mock import patch

import pytest

import ros2cli.helpers
from ros2cli.helpers import before_invocation
from ros2cli.helpers import check_discovery_configuration
from ros2cli.helpers import wait_for


def test_check_discovery_configuration_off_without_peers():
    """Test warning is shown when ROS_AUTOMATIC_DISCOVERY_RANGE=OFF without ROS_STATIC_PEERS."""
    # Reset the module-level flag
    ros2cli.helpers._discovery_warning_shown = False

    env = {
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'OFF',
    }
    # Make sure ROS_STATIC_PEERS is not set
    env_without_peers = {k: v for k, v in os.environ.items() if k != 'ROS_STATIC_PEERS'}
    env_without_peers.update(env)

    # Capture stderr
    stderr_capture = io.StringIO()
    with patch.dict(os.environ, env_without_peers, clear=True):
        with patch('sys.stderr', stderr_capture):
            check_discovery_configuration()

    output = stderr_capture.getvalue()
    assert 'Warning: ROS_AUTOMATIC_DISCOVERY_RANGE=OFF' in output
    assert 'No discovery mechanism is available' in output
    assert 'ROS_STATIC_PEERS' in output
    assert 'LOCALHOST or SUBNET' in output


def test_check_discovery_configuration_off_with_peers():
    """Test no warning when ROS_AUTOMATIC_DISCOVERY_RANGE=OFF with ROS_STATIC_PEERS set."""
    # Reset the module-level flag
    ros2cli.helpers._discovery_warning_shown = False

    env = {
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'OFF',
        'ROS_STATIC_PEERS': '192.168.1.10;192.168.1.11',
    }

    # Capture stderr
    stderr_capture = io.StringIO()
    with patch.dict(os.environ, env, clear=True):
        with patch('sys.stderr', stderr_capture):
            check_discovery_configuration()

    output = stderr_capture.getvalue()
    assert output == '', 'Expected no warning output'


def test_check_discovery_configuration_off_with_empty_peers():
    """Test warning is shown when ROS_STATIC_PEERS is set but empty."""
    # Reset the module-level flag
    ros2cli.helpers._discovery_warning_shown = False

    env = {
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'OFF',
        'ROS_STATIC_PEERS': '',
    }

    # Capture stderr
    stderr_capture = io.StringIO()
    with patch.dict(os.environ, env, clear=True):
        with patch('sys.stderr', stderr_capture):
            check_discovery_configuration()

    output = stderr_capture.getvalue()
    assert 'Warning: ROS_AUTOMATIC_DISCOVERY_RANGE=OFF' in output


def test_check_discovery_configuration_not_set():
    """Test no warning when ROS_AUTOMATIC_DISCOVERY_RANGE is not set (default behavior)."""
    # Reset the module-level flag
    ros2cli.helpers._discovery_warning_shown = False

    # Make sure neither env var is set
    env_clean = {
        k: v for k, v in os.environ.items()
        if k not in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS')
    }

    # Capture stderr
    stderr_capture = io.StringIO()
    with patch.dict(os.environ, env_clean, clear=True):
        with patch('sys.stderr', stderr_capture):
            check_discovery_configuration()

    output = stderr_capture.getvalue()
    assert output == '', 'Expected no warning output'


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


@pytest.mark.parametrize('timeout', [-1, -0.5])
def test_wait_for_negative_timeout_waits_indefinitely(timeout):
    """Test negative timeouts wait until the predicate is ready."""
    results = iter([False, False, True])

    def ready():
        return next(results, True)

    assert wait_for(ready, timeout, period=0.001) is True


def test_wait_for_zero_timeout_does_not_wait():
    """Test a zero timeout returns the current result without waiting."""
    results = iter([False, False, True])

    def ready():
        return next(results, True)

    # The predicate only becomes ready on the third poll, which a
    # zero timeout must never reach.
    assert wait_for(ready, 0, period=0.001) is False


def test_wait_for_positive_timeout_expires():
    """Test a positive timeout returns False if never ready."""
    assert wait_for(lambda: False, 0.01, period=0.001) is False


def test_wait_for_already_ready():
    """Test wait_for returns True at once when the predicate holds."""
    assert wait_for(lambda: True, 0, period=0.001) is True


def test_daemon_port():
    from ros2cli.daemon import get_port
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': ''}):
        assert get_port() == 11511
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': '42'}):
        assert get_port() == 11553
    with patch.dict(os.environ, {'ROS_DOMAIN_ID': 'abc'}):
        with pytest.raises(RuntimeError, match='ROS_DOMAIN_ID must be an integer'):
            get_port()


def test_before_invocation_bound_method_taking_only_func():
    events = []

    def work():
        events.append('work')
        return 42

    class Observer:

        def record(self, func):
            events.append(('hook', func.__name__))

    observer = Observer()
    wrapped = before_invocation(work, observer.record)
    assert wrapped() == 42
    assert events == [('hook', 'work'), 'work']
    assert inspect.signature(wrapped) == inspect.signature(work)


def test_before_invocation_bound_method_variants():
    calls = []

    def add(a, b=0):
        return a + b

    class Observer:

        def notify(self):
            calls.append('notify')

        def record_varargs(self, *args):
            calls.append(('varargs', args[0].__name__, args[1:]))

        def record_all(self, func, *args, **kwargs):
            calls.append(('all', func.__name__, args, kwargs))

    observer = Observer()

    wrapped_notify = before_invocation(add, observer.notify)
    assert wrapped_notify(2, b=3) == 5

    wrapped_varargs = before_invocation(add, observer.record_varargs)
    assert wrapped_varargs(4, 5) == 9

    wrapped_all = before_invocation(add, observer.record_all)
    assert wrapped_all(6, b=7) == 13

    assert calls == [
        'notify',
        ('varargs', 'add', (4, 5)),
        ('all', 'add', (6,), {'b': 7}),
    ]


def test_before_invocation_classmethod_hooks():
    calls = []

    def work():
        return 'ok'

    class ClassObserver:

        @classmethod
        def notify(cls):
            calls.append(('notify', cls.__name__))

        @classmethod
        def record(cls, func):
            calls.append(('record', cls.__name__, func.__name__))

    assert before_invocation(work, ClassObserver.notify)() == 'ok'
    assert before_invocation(work, ClassObserver.record)() == 'ok'
    assert calls == [
        ('notify', 'ClassObserver'),
        ('record', 'ClassObserver', 'work'),
    ]


def test_before_invocation_function_and_callable_object_hooks():
    calls = []

    def work(x):
        return x * 2

    def no_arg_hook():
        calls.append('no_arg')

    def full_hook(func, *args, **kwargs):
        calls.append(('full', func.__name__, args, kwargs))

    class CallableObserver:

        def __call__(self, func, *args, **kwargs):
            calls.append(('callable', func.__name__, args, kwargs))

    assert before_invocation(work, no_arg_hook)(3) == 6
    assert before_invocation(work, full_hook)(4) == 8
    assert before_invocation(work, CallableObserver())(5) == 10
    assert calls == [
        'no_arg',
        ('full', 'work', (4,), {}),
        ('callable', 'work', (5,), {}),
    ]
