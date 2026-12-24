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

import os
import signal
import subprocess
import sys
import time

import pytest


pytestmark = pytest.mark.skipif(
    sys.platform.startswith('win'), reason='uses POSIX signals')


def _standalone(*args):
    # Start a new session, so that the container can be killed with its process group
    return subprocess.Popen(
        ['ros2', 'component', 'standalone', *args],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        env=dict(os.environ, PYTHONUNBUFFERED='1'), start_new_session=True)


def _kill_process_group(process):
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.communicate()


def test_standalone_invalid_container_name():
    process = _standalone(
        'composition', 'composition::Talker', '--container-node-name', '/my_container')
    try:
        _, stderr = process.communicate(timeout=30)
    finally:
        _kill_process_group(process)
    assert process.returncode == 1
    assert stderr.startswith('Invalid container node name:')


def test_standalone_component_fails_to_load():
    process = _standalone('composition', 'composition::NotAComponent')
    try:
        stdout, stderr = process.communicate(timeout=30)
    finally:
        _kill_process_group(process)
    assert process.returncode == 1
    assert 'Failed to load component' in stderr
    assert 'Failed to load component' not in stdout


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_standalone_stops_container_on_signal(sig):
    process = _standalone('composition', 'composition::Talker')
    try:
        time.sleep(3)
        process.send_signal(sig)
        process.communicate(timeout=10)
    finally:
        # also kills the container if it was left running
        _kill_process_group(process)
    assert process.returncode == 0
