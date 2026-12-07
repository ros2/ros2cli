# Copyright 2022 Sony Group Corporation.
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

import functools
import re
import sys
import time
import unittest

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.actions import ResetEnvironment
from launch.event_handlers import OnShutdown

import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import launch_testing.tools
from launch_testing_ros.actions import EnableRmwIsolation
import launch_testing_ros.tools

import pytest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.utilities import get_rmw_implementation_identifier

from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


# Skip cli tests on Windows while they exhibit pathological behavior
# https://github.com/ros2/build_farmer/issues/248
if sys.platform.startswith('win'):
    pytest.skip(
            'CLI tests can block for a pathological amount of time on Windows.',
            allow_module_level=True)


TEST_NODE = 'cli_use_sim_time_test_node'
TEST_NAMESPACE = 'cli_use_sim_time'


@pytest.mark.rostest
@launch_testing.markers.keep_alive
def generate_test_description():
    return LaunchDescription([
        # Always restart daemon to isolate tests.
        ExecuteProcess(
            cmd=['ros2', 'daemon', 'stop'],
            name='daemon-stop',
            on_exit=[
                EnableRmwIsolation(),
                RegisterEventHandler(OnShutdown(on_shutdown=[
                    # Stop daemon in isolated environment with proper ROS_DOMAIN_ID
                    ExecuteProcess(
                        cmd=['ros2', 'daemon', 'stop'],
                        name='daemon-stop-isolated',
                    ),
                    # This must be done after stopping the daemon in the isolated environment
                    ResetEnvironment(),
                ])),
                ExecuteProcess(
                    cmd=['ros2', 'daemon', 'start'],
                    name='daemon-start',
                    on_exit=[
                        launch_testing.actions.ReadyToTest()
                    ],
                )
            ]
        )
    ])


class TestROS2TopicUseSimTime(unittest.TestCase):

    def timer_callback(self):
        msg = Clock()
        msg.clock.sec = self.clock_sec
        self.publisher.publish(msg)
        self.clock_sec += 1

    def wait_for_command_online(self):
        max_seconds_to_wait = 5
        end_time = time.time() + max_seconds_to_wait
        while self.publisher.get_subscription_count() < 1:
            time.sleep(0.1)
            assert time.time() <= end_time  # timeout waiting for command online
        assert self.publisher.get_subscription_count() >= 1

    def setUp(self):
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node(
            TEST_NODE, namespace=TEST_NAMESPACE, context=self.context
        )
        self.publisher = self.node.create_publisher(Clock, '/clock', 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)

    def spin_until_output(self, command, condition, timeout):
        """Spin the test node until condition(output of command) is true or timeout passes."""
        deadline = time.monotonic() + timeout
        while True:
            try:
                output = command.output
            except KeyError:
                # The command has not printed anything yet.
                output = ''
            if condition(output):
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            # Cap the wait so that the condition is checked often.
            self.executor.spin_once(timeout_sec=min(remaining, 0.1))

    @launch_testing.markers.retry_on_failure(times=5)
    def test_pub_times(self, launch_service, proc_info, proc_output):
        # test method:
        #   speed up sim time to half second, then expect the process
        #   will end at half time compare to system time (5s).

        # Start the timer from 1 second, so that 1st message fires event.
        self.clock_sec = 1
        # Let's speed up 2x fast
        rate = 0.5
        clock_timer = self.node.create_timer(rate, self.timer_callback)

        try:
            # pub 5 times with default rate of 1 hz.
            command_action = ExecuteProcess(
                cmd=['ros2', 'topic', 'pub', '-t', str(5), '-w', '0', '-s',
                     '/clitest/topic/pub', 'std_msgs/String', 'data: hello'],
                additional_env={
                    'PYTHONUNBUFFERED': '1'
                },
            )
            with launch_testing.tools.launch_process(
                launch_service, command_action, proc_info, proc_output,
                output_filter=launch_testing_ros.tools.basic_output_filter(
                    filtered_rmw_implementation=get_rmw_implementation_identifier()
                )
            ) as command:
                # Check if the command line is ready to receive /clock messages
                self.wait_for_command_online()
                # The process will end up in around 2.5s
                self.spin_until_output(command, lambda output: command.terminated, timeout=3)
                assert command.wait_for_shutdown(timeout=5)
            assert launch_testing.tools.expect_output(
                expected_lines=[
                    'publisher: beginning loop',
                    "publishing #1: std_msgs.msg.String(data='hello')",
                    '',
                    "publishing #2: std_msgs.msg.String(data='hello')",
                    '',
                    "publishing #3: std_msgs.msg.String(data='hello')",
                    '',
                    "publishing #4: std_msgs.msg.String(data='hello')",
                    '',
                    "publishing #5: std_msgs.msg.String(data='hello')",
                    '',
                ],
                text=command.output,
                strict=False
            )

        finally:
            # Cleanup
            self.node.destroy_timer(clock_timer)

    @launch_testing.markers.retry_on_failure(times=5)
    def test_pub_hz(self, launch_service, proc_info, proc_output):
        # test method:
        #   the default publish rate is 1 hz, then we speed up the
        #   sim time to half second, then we expect the rate to 0.5 hz.
        topic = '/clitest/topic/hz'
        publisher = self.node.create_publisher(String, topic, 10)
        assert publisher

        self.pub_times = 10

        def publish_message():
            if self.pub_times == 0:
                self.node.destroy_timer(publish_timer)
            publisher.publish(String(data='hello'))
            self.pub_times -= 1

        publish_timer = self.node.create_timer(1.0, publish_message)

        self.clock_sec = 0
        # Let's speed up 2x fast
        rate = 0.5
        clock_timer = self.node.create_timer(rate, self.timer_callback)

        try:
            command_action = ExecuteProcess(
                cmd=['ros2', 'topic', 'hz', '-s', topic],
                additional_env={
                    'PYTHONUNBUFFERED': '1'
                },
                output='screen'
            )
            with launch_testing.tools.launch_process(
                launch_service, command_action, proc_info, proc_output,
                output_filter=launch_testing_ros.tools.basic_output_filter(
                    filtered_rmw_implementation=get_rmw_implementation_identifier()
                )
            ) as command:
                # Check if the command line is ready to receive /clock messages
                self.wait_for_command_online()
                self.spin_until_output(
                    command, lambda output: re.search(r'average rate: 0.500', output),
                    timeout=5)
                assert command.wait_for_output(functools.partial(
                    launch_testing.tools.expect_output, expected_lines=[
                        # without speed up, the average rate should be 1.0
                        re.compile(r'average rate: 0.500'),
                    ], strict=False
                ), timeout=10), 'Echo CLI did not print expected message'
            assert command.wait_for_shutdown(timeout=10)

        finally:
            # Cleanup
            self.node.destroy_timer(publish_timer)
            self.node.destroy_timer(clock_timer)
            self.node.destroy_publisher(publisher)

    @launch_testing.markers.retry_on_failure(times=5)
    def test_pub_bw(self, launch_service, proc_info, proc_output):
        # test method:
        #   the default average band width is 16 B/s, then we speed up the
        #   sim time to half second, then we expect the average band width
        #   to 8 B/s.
        topic = '/clitest/topic/bw'
        publisher = self.node.create_publisher(String, topic, 10)
        assert publisher

        self.pub_times = 10

        def publish_message():
            if self.pub_times == 0:
                self.node.destroy_timer(publish_timer)
            publisher.publish(String(data='hello'))
            self.pub_times -= 1

        publish_timer = self.node.create_timer(1.0, publish_message)

        self.clock_sec = 0
        # Let's speed up 2x fast
        rate = 0.5
        clock_timer = self.node.create_timer(rate, self.timer_callback)

        try:
            command_action = ExecuteProcess(
                cmd=['ros2', 'topic', 'bw', '-s', '-w', '10', topic],
                additional_env={
                    'PYTHONUNBUFFERED': '1'
                },
                output='screen'
            )
            with launch_testing.tools.launch_process(
                launch_service, command_action, proc_info, proc_output,
                output_filter=launch_testing_ros.tools.basic_output_filter(
                    filtered_rmw_implementation=get_rmw_implementation_identifier()
                )
            ) as command:
                # Check if the command line is ready to receive /clock messages
                self.wait_for_command_online()
                self.spin_until_output(
                    command, lambda output: re.search(r'(8|9) B/s from \d+ messages', output),
                    timeout=10)
                assert command.wait_for_output(functools.partial(
                    launch_testing.tools.expect_output, expected_lines=[
                        # without speed up, the average band width should be 16 B
                        re.compile(r'(8|9) B/s from \d+ messages'),
                        re.compile(
                            r'\s*Message size mean: (14|16) B min: (14|16) B max: (14|16) B')
                    ], strict=False
                ), timeout=10), 'Echo CLI did not print expected message'
            assert command.wait_for_shutdown(timeout=5)

        finally:
            # Cleanup
            self.node.destroy_timer(publish_timer)
            self.node.destroy_timer(clock_timer)
            self.node.destroy_publisher(publisher)
