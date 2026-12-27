# Copyright 2017 Open Source Robotics Foundation, Inc.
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

import ast
import contextlib
import os
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import ExecuteProcess

import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import launch_testing.tools

import pytest

try:
    import tomllib
except ImportError:
    # tomllib was added in Python 3.11
    tomllib = None


# Skip cli tests on Windows while they exhibit pathological behavior
# https://github.com/ros2/build_farmer/issues/248
if sys.platform.startswith('win'):
    pytest.skip(
            'CLI tests can block for a pathological amount of time on Windows.',
            allow_module_level=True)


some_cli_packages = [
    'ros2cli',
    'ros2pkg'
]

# Characters which have to be escaped in XML, in a Python string or in a TOML string
special_characters = '<&>\'"\\'


@pytest.mark.rostest
@launch_testing.markers.keep_alive
def generate_test_description():
    return LaunchDescription([launch_testing.actions.ReadyToTest()])


class TestROS2PkgCLI(unittest.TestCase):

    @classmethod
    def setUpClass(
        cls,
        launch_service,
        proc_info,
        proc_output
    ):
        @contextlib.contextmanager
        def launch_pkg_command(self, arguments, **kwargs):
            pkg_command_action = ExecuteProcess(
                cmd=['ros2', 'pkg', *arguments],
                additional_env={'PYTHONUNBUFFERED': '1'},
                name='ros2pkg-cli',
                output='screen',
                **kwargs
            )
            with launch_testing.tools.launch_process(
                launch_service, pkg_command_action, proc_info, proc_output
            ) as pkg_command:
                yield pkg_command
        cls.launch_pkg_command = launch_pkg_command

    def test_list_packages(self):
        with self.launch_pkg_command(arguments=['list']) as pkg_command:
            assert pkg_command.wait_for_shutdown(timeout=2)
        assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
        output_lines = pkg_command.output.splitlines()
        assert all(pkg in output_lines for pkg in some_cli_packages)

    def test_package_prefix(self):
        with self.launch_pkg_command(arguments=['prefix', 'ros2cli']) as pkg_command:
            assert pkg_command.wait_for_shutdown(timeout=2)
        assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
        output_lines = pkg_command.output.splitlines()
        assert len(output_lines) == 1
        prefix_path = output_lines[0]
        assert os.path.isdir(prefix_path)

    def test_not_a_package_prefix(self):
        with self.launch_pkg_command(arguments=['prefix', 'not_a_package']) as pkg_command:
            assert pkg_command.wait_for_shutdown(timeout=2)
        assert pkg_command.exit_code == 1
        assert launch_testing.tools.expect_output(
            expected_lines=["Package 'not_a_package' not found"],
            text=pkg_command.output,
            strict=True
        )

    def test_xml(self):
        with self.launch_pkg_command(arguments=['xml', 'ros2cli']) as pkg_command:
            assert pkg_command.wait_for_shutdown(timeout=2)
        assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
        root = ET.XML(pkg_command.output)
        assert root.tag == 'package'
        assert root.find('name').text == 'ros2cli'

    def test_xml_tag(self):
        with self.launch_pkg_command(
            arguments=['xml', 'ros2cli', '-t', 'description']
        ) as pkg_command:
            assert pkg_command.wait_for_shutdown(timeout=2)
        assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
        assert pkg_command.output.splitlines() == [
            'Framework for ROS 2 command line tools.']

    def test_xml_tag_with_children(self):
        with self.launch_pkg_command(
            arguments=['xml', 'ros2cli', '-t', 'export']
        ) as pkg_command:
            assert pkg_command.wait_for_shutdown(timeout=2)
        assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
        root = ET.XML(pkg_command.output)
        assert root.tag == 'export'
        assert root.find('build_type').text == 'ament_python'

    def test_not_a_package_xml(self):
        with self.launch_pkg_command(arguments=['xml', 'not_a_package']) as pkg_command:
            assert pkg_command.wait_for_shutdown(timeout=2)
        assert pkg_command.exit_code == 1
        assert launch_testing.tools.expect_output(
            expected_lines=["Package 'not_a_package' not found"],
            text=pkg_command.output,
            strict=True
        )

    def test_create_package_destination_is_a_file(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            destination = os.path.join(tmpdir, 'a_file')
            open(destination, 'w').close()
            with self.launch_pkg_command(
                arguments=[
                    'create', 'a_package',
                    '--destination-directory', destination,
                    '--maintainer-name', 'Jane Doe',
                    '--maintainer-email', 'jane@example.com',
                ]
            ) as pkg_command:
                assert pkg_command.wait_for_shutdown(timeout=5)
            assert pkg_command.exit_code == 1
            assert 'Unable to create the package:' in pkg_command.output
            assert 'Traceback' not in pkg_command.output

    def test_create_package_ament_cmake(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            with self.launch_pkg_command(
                arguments=[
                    'create', 'a_test_package',
                    '--package-format', '3',
                    '--description', 'A test package dummy description',
                    '--license', 'Apache-2.0',
                    '--build-type', 'ament_cmake',
                    '--dependencies', 'ros2pkg',
                    '--maintainer-email', 'nobody@nowhere.com',
                    '--maintainer-name', 'Nobody',
                    '--node-name', 'test_node',
                    '--library-name', 'test_library'
                ], cwd=tmpdir
            ) as pkg_command:
                assert pkg_command.wait_for_shutdown(timeout=5)
            assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
            assert launch_testing.tools.expect_output(
                expected_lines=[
                    'going to create a new package',
                    'package name: a_test_package',
                    'destination directory: ' + os.path.realpath(tmpdir),
                    'package format: 3',
                    'version: 0.0.0',
                    'description: A test package dummy description',
                    "maintainer: ['Nobody <nobody@nowhere.com>']",
                    "licenses: ['Apache-2.0']",
                    'build type: ament_cmake',
                    "dependencies: ['ros2pkg']",
                    'node_name: test_node',
                    'library_name: test_library',
                    'creating folder ' + os.path.join('.', 'a_test_package'),
                    'creating ' + os.path.join('.', 'a_test_package', 'package.xml'),
                    'creating source and include folder',
                    'creating folder ' + os.path.join('.', 'a_test_package', 'src'),
                    'creating folder ' + os.path.join(
                        '.', 'a_test_package', 'include', 'a_test_package'
                    ),
                    'creating ' + os.path.join('.', 'a_test_package', 'CMakeLists.txt'),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'src', 'test_node.cpp'
                    ),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'include', 'a_test_package', 'test_library.hpp'
                    ),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'src', 'test_library.cpp'
                    ),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'include', 'a_test_package', 'visibility_control.h'
                    ),
                ],
                text=pkg_command.output,
                strict=True
            )
            # Check layout
            assert os.path.isdir(os.path.join(tmpdir, 'a_test_package'))
            assert os.path.isfile(os.path.join(tmpdir, 'a_test_package', 'package.xml'))
            assert os.path.isfile(os.path.join(tmpdir, 'a_test_package', 'CMakeLists.txt'))
            assert os.path.isfile(os.path.join(tmpdir, 'a_test_package', 'LICENSE'))
            assert os.path.isfile(
                os.path.join(tmpdir, 'a_test_package', 'src', 'test_node.cpp')
            )
            assert os.path.isfile(
                os.path.join(tmpdir, 'a_test_package', 'src', 'test_library.cpp')
            )
            assert os.path.isfile(os.path.join(
                tmpdir, 'a_test_package', 'include', 'a_test_package', 'test_library.hpp'
            ))
            assert os.path.isfile(os.path.join(
                tmpdir, 'a_test_package', 'include', 'a_test_package', 'visibility_control.h'
            ))
            # Check package.xml
            tree = ET.parse(os.path.join(tmpdir, 'a_test_package', 'package.xml'))
            root = tree.getroot()
            assert root.tag == 'package'
            assert root.attrib['format'] == '3'
            assert root.find('name').text == 'a_test_package'
            assert root.find('description').text == 'A test package dummy description'
            assert root.find('maintainer').text == 'Nobody'
            assert root.find('maintainer').attrib['email'] == 'nobody@nowhere.com'
            assert root.find('license').text == 'Apache-2.0'
            assert root.find('buildtool_depend').text == 'ament_cmake_ros'
            assert root.find('depend').text == 'ros2pkg'
            assert root.find('.//build_type').text == 'ament_cmake'

    def test_create_package_cmake(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            with self.launch_pkg_command(
                arguments=[
                    'create', 'a_test_package',
                    '--package-format', '3',
                    '--description', 'A test package dummy description',
                    '--license', 'Apache-2.0',
                    '--build-type', 'cmake',
                    '--dependencies', 'ros2pkg',
                    '--maintainer-email', 'nobody@nowhere.com',
                    '--maintainer-name', 'Nobody',
                    '--node-name', 'test_node',
                    '--library-name', 'test_library'
                ], cwd=tmpdir
            ) as pkg_command:
                assert pkg_command.wait_for_shutdown(timeout=5)
            assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
            assert launch_testing.tools.expect_output(
                expected_lines=[
                    'going to create a new package',
                    'package name: a_test_package',
                    'destination directory: ' + os.path.realpath(tmpdir),
                    'package format: 3',
                    'version: 0.0.0',
                    'description: A test package dummy description',
                    "maintainer: ['Nobody <nobody@nowhere.com>']",
                    "licenses: ['Apache-2.0']",
                    'build type: cmake',
                    "dependencies: ['ros2pkg']",
                    'node_name: test_node',
                    'library_name: test_library',
                    'creating folder ' + os.path.join('.', 'a_test_package'),
                    'creating ' + os.path.join('.', 'a_test_package', 'package.xml'),
                    'creating source and include folder',
                    'creating folder ' + os.path.join('.', 'a_test_package', 'src'),
                    'creating folder ' + os.path.join(
                        '.', 'a_test_package', 'include', 'a_test_package'
                    ),
                    'creating ' + os.path.join('.', 'a_test_package', 'CMakeLists.txt'),
                    # CMake packages get *Config.cmake.in and *ConfigVersion.cmake.in
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'a_test_packageConfig.cmake.in'
                    ),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'a_test_packageConfigVersion.cmake.in'
                    ),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'src', 'test_node.cpp'
                    ),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'include', 'a_test_package', 'test_library.hpp'
                    ),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'src', 'test_library.cpp'
                    ),
                    'creating ' + os.path.join(
                        '.', 'a_test_package', 'include', 'a_test_package', 'visibility_control.h'
                    ),
                ],
                text=pkg_command.output,
                strict=True
            )
            # Check layout
            assert os.path.isdir(os.path.join(tmpdir, 'a_test_package'))
            assert os.path.isfile(os.path.join(tmpdir, 'a_test_package', 'package.xml'))
            assert os.path.isfile(os.path.join(tmpdir, 'a_test_package', 'CMakeLists.txt'))
            assert os.path.isfile(os.path.join(tmpdir, 'a_test_package', 'LICENSE'))
            assert os.path.isfile(
                os.path.join(tmpdir, 'a_test_package', 'src', 'test_node.cpp')
            )
            assert os.path.isfile(
                os.path.join(tmpdir, 'a_test_package', 'src', 'test_library.cpp')
            )
            assert os.path.isfile(os.path.join(
                tmpdir, 'a_test_package', 'include', 'a_test_package', 'test_library.hpp'
            ))
            assert os.path.isfile(os.path.join(
                tmpdir, 'a_test_package', 'include', 'a_test_package', 'visibility_control.h'
            ))
            # Check package.xml
            tree = ET.parse(os.path.join(tmpdir, 'a_test_package', 'package.xml'))
            root = tree.getroot()
            assert root.tag == 'package'
            assert root.attrib['format'] == '3'
            assert root.find('name').text == 'a_test_package'
            assert root.find('description').text == 'A test package dummy description'
            assert root.find('maintainer').text == 'Nobody'
            assert root.find('maintainer').attrib['email'] == 'nobody@nowhere.com'
            assert root.find('license').text == 'Apache-2.0'
            assert root.find('buildtool_depend').text == 'cmake'
            assert root.find('depend').text == 'ros2pkg'
            assert root.find('.//build_type').text == 'cmake'

    def test_create_ament_python_rejects_invalid_names(self):
        for package, args, invalid_name in (
            ('test-pkg', [], 'package name'),
            ('test-pkg', ['--node-name', 'test_node'], 'package name'),
            ('test_pkg', ['--node-name', 'test-node'], 'node name'),
            ('test_pkg', ['--library-name', 'test-lib'], 'library name'),
            ('my.pkg', [], 'package name'),
            ('class', [], 'package name'),
            ('test_pkg', ['--node-name', 'my node'], 'node name'),
            ('test_pkg', ['--node-name', 'my.node'], 'node name'),
            ('test_pkg', ['--node-name', 'class'], 'node name'),
            ('test_pkg', ['--library-name', 'my lib'], 'library name'),
            ('test_pkg', ['--library-name', 'class'], 'library name'),
            ('test_pkg', ['--library-name', '1lib'], 'library name'),
        ):
            with self.subTest(package=package, args=args), tempfile.TemporaryDirectory() as tmpdir:
                with self.launch_pkg_command(
                    arguments=[
                        'create', package, '--build-type', 'ament_python',
                        *args, '--license', 'Apache-2.0',
                        '--maintainer-name', 'Jane Doe',
                        '--maintainer-email', 'jane@example.com',
                    ], cwd=tmpdir
                ) as pkg_command:
                    assert pkg_command.wait_for_shutdown(timeout=5)
                assert pkg_command.exit_code == 1
                assert invalid_name in pkg_command.output
                if '-' in package or (args and '-' in args[-1]):
                    assert 'hyphen' in pkg_command.output
                else:
                    assert 'Python identifier' in pkg_command.output
                assert not os.path.exists(os.path.join(tmpdir, package))

    def test_create_ament_python_valid_names(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            with self.launch_pkg_command(
                arguments=[
                    'create', 'test_pkg', '--build-type', 'ament_python',
                    '--node-name', 'match', '--library-name', '_lib2',
                    '--license', 'Apache-2.0',
                    '--maintainer-name', 'Jane Doe',
                    '--maintainer-email', 'jane@example.com',
                ], cwd=tmpdir
            ) as pkg_command:
                assert pkg_command.wait_for_shutdown(timeout=5)
            assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
            source = os.path.join(tmpdir, 'test_pkg', 'test_pkg')
            assert os.path.isfile(os.path.join(source, 'match.py'))
            assert os.path.isfile(os.path.join(source, '_lib2', '__init__.py'))

    def test_create_package_ament_python_special_characters(self):
        description = 'A test package dummy description\r\non two lines ' + special_characters
        package_license = 'Apache-2.0 ' + special_characters
        maintainer_email = 'nobody' + special_characters + '@nowhere.com'
        maintainer_name = "Conor O'Brien " + special_characters
        with tempfile.TemporaryDirectory() as tmpdir:
            with self.launch_pkg_command(
                arguments=[
                    'create', 'a_test_package',
                    '--description', description,
                    '--license', package_license,
                    '--build-type', 'ament_python',
                    '--maintainer-email', maintainer_email,
                    '--maintainer-name', maintainer_name
                ], cwd=tmpdir
            ) as pkg_command:
                assert pkg_command.wait_for_shutdown(timeout=5)
            assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
            # Check package.xml
            tree = ET.parse(os.path.join(tmpdir, 'a_test_package', 'package.xml'))
            root = tree.getroot()
            assert root.find('description').text == description
            assert root.find('maintainer').text == maintainer_name
            assert root.find('maintainer').attrib['email'] == maintainer_email
            assert root.find('license').text == package_license
            # Check setup.py
            with open(os.path.join(tmpdir, 'a_test_package', 'setup.py'), 'r') as h:
                setup_py = ast.parse(h.read())
            setup_calls = [
                node for node in ast.walk(setup_py)
                if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'setup'
            ]
            assert len(setup_calls) == 1
            setup_arguments = {keyword.arg: keyword.value for keyword in setup_calls[0].keywords}
            assert ast.literal_eval(setup_arguments['description']) == description
            assert ast.literal_eval(setup_arguments['license']) == package_license
            assert ast.literal_eval(setup_arguments['maintainer']) == maintainer_name
            assert ast.literal_eval(setup_arguments['maintainer_email']) == maintainer_email

    @unittest.skipIf(tomllib is None, 'tomllib requires Python 3.11 or newer')
    def test_create_package_ament_cargo_special_characters(self):
        maintainer_email = 'nobody' + special_characters + '@nowhere.com'
        # TOML does not allow a literal U+007F, and a character outside of the BMP must not
        # be written as a surrogate pair
        maintainer_name = 'Nobody ' + special_characters + '\x7f\N{ROCKET}'
        with tempfile.TemporaryDirectory() as tmpdir:
            with self.launch_pkg_command(
                arguments=[
                    'create', 'a_test_package',
                    '--build-type', 'ament_cargo',
                    '--maintainer-email', maintainer_email,
                    '--maintainer-name', maintainer_name
                ], cwd=tmpdir
            ) as pkg_command:
                assert pkg_command.wait_for_shutdown(timeout=5)
            assert pkg_command.exit_code == launch_testing.asserts.EXIT_OK
            # Check Cargo.toml
            with open(os.path.join(tmpdir, 'a_test_package', 'Cargo.toml'), 'rb') as h:
                cargo_toml = tomllib.load(h)
            assert cargo_toml['package']['authors'] == [
                f'{maintainer_name} <{maintainer_email}>'
            ]
