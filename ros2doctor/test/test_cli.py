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

from argparse import ArgumentParser
from argparse import Namespace
import socket
import unittest
import unittest.mock as mock
import uuid

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.actions import ResetEnvironment
from launch.event_handlers import OnShutdown

import launch_testing.actions
import launch_testing.markers
from launch_testing_ros.actions import EnableRmwIsolation

import pytest

from ros2doctor.verb.hello import DEFAULT_GROUP
from ros2doctor.verb.hello import HelloMulticastUDPReceiver
from ros2doctor.verb.hello import HelloMulticastUDPSender
from ros2doctor.verb.hello import HelloVerb
from ros2doctor.verb.hello import SummaryTable


@pytest.mark.rostest
@launch_testing.markers.keep_alive
def generate_test_description():
    return LaunchDescription([
        ExecuteProcess(
            cmd=['ros2', 'daemon', 'stop'],
            name='daemon-stop',
            on_exit=[
                EnableRmwIsolation(),
                RegisterEventHandler(OnShutdown(on_shutdown=[
                    ResetEnvironment(),
                ])),
                launch_testing.actions.ReadyToTest()
            ]
        )
    ])


def _free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('', 0))
        return sock.getsockname()[1]


def _generate_expected_summary_table(hostname):
    """Generate expected summary table for one emit period on a single host."""
    expected_summary = SummaryTable()
    # 1 pub/send and matching local sub/receive per default emit period
    expected_summary.increment_pub()
    expected_summary.increment_sub(hostname)
    expected_summary.increment_send()
    expected_summary.increment_receive(hostname)
    return expected_summary


class TestROS2DoctorCLI(unittest.TestCase):

    def test_hello_single_host(self):
        """Run HelloVerb for one emit period on a single host."""
        run_id = uuid.uuid4().hex
        args = Namespace()
        args.topic = f'/canyouhearme_{run_id}'
        args.emit_period = 0.1
        args.print_period = 1.0
        args.group = DEFAULT_GROUP
        args.port = _free_port()
        args.ttl = None
        args.once = True
        hostname = f'!nv@lid-n*de-n4me-{run_id}'
        with mock.patch('socket.gethostname', return_value=hostname):
            summary = SummaryTable()
            hello_verb = HelloVerb()
            hello_verb.main(args=args, summary_table=summary)
            expected_summary = _generate_expected_summary_table(hostname)
            self.assertEqual(summary._pub, expected_summary._pub)
            self.assertEqual(summary._sub, expected_summary._sub)
            self.assertEqual(summary._send, expected_summary._send)
            self.assertEqual(summary._receive, expected_summary._receive)

    def test_hello_rejects_invalid_multicast_groups(self):
        """Reject invalid multicast group arguments."""
        parser = ArgumentParser()
        HelloVerb().add_arguments(parser, 'ros2 doctor hello')
        for group in ['127.0.0.1', 'not-an-address', 'ff02::1']:
            with self.subTest(group=group):
                with self.assertRaises(SystemExit) as context:
                    parser.parse_args(['--group', group])
                self.assertEqual(context.exception.code, 2)

    def test_hello_single_host_custom_group_and_port(self):
        """Run HelloVerb with a custom multicast group and port."""
        run_id = uuid.uuid4().hex
        group = '225.0.0.2'
        port = _free_port()
        parser = ArgumentParser()
        hello_verb = HelloVerb()
        hello_verb.add_arguments(parser, 'ros2 doctor hello')
        args = parser.parse_args([
            '--topic', f'/canyouhearme_{run_id}',
            '--group', group, '--port', str(port), '--once'])
        hostname = f'!nv@lid-n*de-n4me-{run_id}'
        with mock.patch('socket.gethostname', return_value=hostname), \
                mock.patch(
                    'ros2doctor.verb.hello.HelloMulticastUDPSender',
                    wraps=HelloMulticastUDPSender) as sender, \
                mock.patch(
                    'ros2doctor.verb.hello.HelloMulticastUDPReceiver',
                    wraps=HelloMulticastUDPReceiver) as receiver, \
                mock.patch.object(
                    SummaryTable, 'format_print_summary',
                    wraps=SummaryTable.format_print_summary,
                    autospec=True) as format_print_summary:
            summary = SummaryTable()
            hello_verb.main(args=args, summary_table=summary)
            expected_summary = _generate_expected_summary_table(hostname)
            self.assertEqual(summary._pub, expected_summary._pub)
            self.assertEqual(summary._sub, expected_summary._sub)
            self.assertEqual(summary._send, expected_summary._send)
            self.assertEqual(summary._receive, expected_summary._receive)
            sender.assert_called_once_with(
                summary, group=args.group, port=args.port, ttl=args.ttl)
            receiver.assert_called_once_with(
                summary, group=args.group, port=args.port)
            format_print_summary.assert_called_once_with(
                summary, args.topic, args.print_period,
                group=args.group, port=args.port)
