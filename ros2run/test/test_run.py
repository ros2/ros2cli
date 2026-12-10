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

from argparse import Namespace
from unittest.mock import patch

from ros2pkg.api import PackageNotFound
from ros2run.api import MultipleExecutables
from ros2run.command.run import RunCommand


def _run(package_name, executable_name):
    args = Namespace(
        package_name=package_name, executable_name=executable_name, argv=[], prefix=None)
    return RunCommand().main(parser=None, args=args)


def test_package_not_found():
    with patch('ros2run.command.run.get_executable_path') as get_executable_path:
        get_executable_path.side_effect = PackageNotFound('my_package')
        assert _run('my_package', 'my_exec') == "Package 'my_package' not found"


def test_package_not_found_without_executable_name():
    with patch('ros2run.command.run.get_executable_paths') as get_executable_paths:
        get_executable_paths.side_effect = PackageNotFound('my_package')
        assert _run('my_package', None) == "Package 'my_package' not found"


def test_executable_not_found():
    with patch('ros2run.command.run.get_executable_path') as get_executable_path:
        get_executable_path.return_value = None
        assert _run('my_package', 'my_exec') == \
            "Executable 'my_exec' not found in package 'my_package'"


def test_multiple_executables():
    with patch('ros2run.command.run.get_executable_path') as get_executable_path:
        get_executable_path.side_effect = MultipleExecutables(['/a/my_exec', '/b/my_exec'])
        assert _run('my_package', 'my_exec') == \
            'Multiple executables found:\n- /a/my_exec\n- /b/my_exec'
