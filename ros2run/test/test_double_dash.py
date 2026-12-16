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

import argparse
import sys

import pytest

from ros2run.command import run as run_command


@pytest.mark.parametrize('arguments, expected', [
    (['pkg', 'exe'], []),
    (['pkg', 'exe', 'foo', 'bar'], ['foo', 'bar']),
    (['pkg', 'exe', '--', 'foo', 'bar'], ['--', 'foo', 'bar']),
    (['pkg', 'exe', 'foo', '--', 'bar'], ['foo', '--', 'bar']),
    (['pkg', 'exe', '--', '--', 'x'], ['--', '--', 'x']),
    (['pkg', 'exe', '--'], ['--']),
    (['pkg', 'exe', '-h'], ['-h']),
    (['pkg', 'exe', '--ros-args', '-r', '__node:=foo'], ['--ros-args', '-r', '__node:=foo']),
    (['--prefix', 'gdb', 'pkg', 'exe', '--', 'x'], ['--', 'x']),
    # a '--' before the package or the executable name is not passed
    (['--', 'pkg', 'exe', 'x'], ['x']),
    (['pkg', '--', 'exe', 'x'], ['x']),
])
def test_arguments_are_passed(monkeypatch, arguments, expected):
    command_line = ['ros2', 'run', *arguments]
    monkeypatch.setattr(sys, 'argv', command_line)
    monkeypatch.setattr(
        run_command, 'get_executable_path',
        lambda *, package_name, executable_name: '/path/to/' + executable_name)
    calls = []
    monkeypatch.setattr(
        run_command, 'run_executable',
        lambda *, path, argv, prefix: calls.append(argv) or 0)

    parser = argparse.ArgumentParser()
    command = run_command.RunCommand()
    command.add_arguments(parser, 'ros2')
    args = parser.parse_args(arguments)

    assert command.main(parser=parser, args=args) == 0
    assert calls == [expected]


def test_other_command_line_is_ignored():
    # If the command line does not match, e.g. when main() is called with
    # other arguments, nothing is added.
    restore = run_command.restore_double_dash
    assert restore(['x'], 'exe', ['ros2', 'run', 'pkg', 'other', 'x']) == ['x']
    assert restore([], 'exe', ['--']) == []
