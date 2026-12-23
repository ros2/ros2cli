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

import contextlib
from pathlib import Path
import sys
import time
import unittest
import xmlrpc

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.actions import ResetEnvironment
from launch.actions import SetEnvironmentVariable
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import launch_testing.tools
from launch_testing_ros.actions import EnableRmwIsolation
import launch_testing_ros.tools

import pytest

import rclpy
from rclpy.utilities import get_available_rmw_implementations

from ros2cli.helpers import get_rmw_additional_env
from ros2cli.node.strategy import NodeStrategy


TEST_NODE = 'test_node1'
TEST_NAMESPACE = '/test'

TEST_TIMEOUT = 20.0

# Skip cli tests on Windows while they exhibit pathological behavior
# https://github.com/ros2/build_farmer/issues/248
if sys.platform.startswith('win'):
    pytest.skip(
            'CLI tests can block for a pathological amount of time on Windows.',
            allow_module_level=True)


@pytest.mark.rostest
@launch_testing.parametrize('rmw_implementation', get_available_rmw_implementations())
def generate_test_description(rmw_implementation):
    path_to_fixtures = Path(__file__).parent / 'fixtures'
    additional_env = get_rmw_additional_env(rmw_implementation)
    set_env_actions = [SetEnvironmentVariable(k, v) for k, v in additional_env.items()]

    path_to_parameter_node_script = path_to_fixtures / 'parameter_node.py'
    parameter_node = Node(
        executable=sys.executable,
        name=TEST_NODE,
        namespace=TEST_NAMESPACE,
        arguments=[str(path_to_parameter_node_script)],
    )

    return LaunchDescription([
        ExecuteProcess(
            cmd=['ros2', 'daemon', 'stop'],
            name='daemon-stop',
            on_exit=[
                *set_env_actions,
                EnableRmwIsolation(),
                RegisterEventHandler(OnShutdown(on_shutdown=[
                    ExecuteProcess(
                        cmd=['ros2', 'daemon', 'stop'],
                        name='daemon-stop-isolated',
                        additional_env=dict(additional_env),
                    ),
                    ResetEnvironment(),
                ])),
                ExecuteProcess(
                    cmd=['ros2', 'daemon', 'start'],
                    name='daemon-start',
                    on_exit=[
                        parameter_node,
                        launch_testing.actions.ReadyToTest(),
                    ],
                )
            ]
        ),
    ])


class TestVerbDescribe(unittest.TestCase):

    @classmethod
    def setUpClass(
        cls,
        launch_service,
        proc_info,
        proc_output,
        rmw_implementation
    ):
        rmw_implementation_filter = launch_testing_ros.tools.basic_output_filter(
            filtered_rmw_implementation=rmw_implementation
        )

        @contextlib.contextmanager
        def launch_param_describe_command(self, arguments):
            param_describe_command_action = ExecuteProcess(
                cmd=['ros2', 'param', 'describe', *arguments],
                name='ros2param-describe-cli',
                output='screen'
            )
            with launch_testing.tools.launch_process(
                launch_service, param_describe_command_action, proc_info, proc_output,
                output_filter=rmw_implementation_filter
            ) as param_describe_command:
                yield param_describe_command
        cls.launch_param_describe_command = launch_param_describe_command

    def setUp(self):
        start_time = time.time()
        timed_out = True
        with NodeStrategy(None) as node:
            while (time.time() - start_time) < TEST_TIMEOUT:
                try:
                    services = node.get_service_names_and_types_by_node(
                        TEST_NODE, TEST_NAMESPACE)
                except rclpy.node.NodeNameNonExistentError:
                    continue
                except ConnectionRefusedError:
                    continue
                except xmlrpc.client.Fault as e:
                    if 'NodeNameNonExistentError' in e.faultString:
                        continue
                    raise

                service_names = [name_type_tuple[0] for name_type_tuple in services]
                if (
                    len(service_names) > 0
                    and f'{TEST_NAMESPACE}/{TEST_NODE}/describe_parameters' in service_names
                ):
                    timed_out = False
                    break
        if timed_out:
            self.fail(f'CLI daemon failed to find test node after {TEST_TIMEOUT} seconds')

    # -------------------------------------------------------------------------
    @launch_testing.markers.retry_on_failure(times=5, delay=1)
    def test_verb_describe_param(self):
        with self.launch_param_describe_command(
            arguments=[f'{TEST_NAMESPACE}/{TEST_NODE}', 'int_param']
        ) as param_describe_command:
            assert param_describe_command.wait_for_shutdown(timeout=TEST_TIMEOUT)
        assert param_describe_command.exit_code == launch_testing.asserts.EXIT_OK
        assert launch_testing.tools.expect_output(
            expected_lines=['Parameter name: int_param', '  Type: integer'],
            text=param_describe_command.output,
            strict=False
        )

    @launch_testing.markers.retry_on_failure(times=5, delay=1)
    def test_verb_describe_nonexistent_param(self):
        with self.launch_param_describe_command(
            arguments=[f'{TEST_NAMESPACE}/{TEST_NODE}', 'nonexistent_param']
        ) as param_describe_command:
            assert param_describe_command.wait_for_shutdown(timeout=TEST_TIMEOUT)
        assert param_describe_command.exit_code != launch_testing.asserts.EXIT_OK
        assert "Parameter(s) 'nonexistent_param' not declared on node" in \
            param_describe_command.output

    @launch_testing.markers.retry_on_failure(times=5, delay=1)
    def test_verb_describe_some_nonexistent_params(self):
        with self.launch_param_describe_command(
            arguments=[f'{TEST_NAMESPACE}/{TEST_NODE}', 'int_param', 'nonexistent_param']
        ) as param_describe_command:
            assert param_describe_command.wait_for_shutdown(timeout=TEST_TIMEOUT)
        assert param_describe_command.exit_code != launch_testing.asserts.EXIT_OK
        assert 'Parameter name: int_param' in param_describe_command.output
        assert "Parameter(s) 'nonexistent_param' not declared on node" in \
            param_describe_command.output
