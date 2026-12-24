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

from argparse import ArgumentParser
import socket
import threading
import time
from unittest import mock

import pytest

from ros2doctor.verb.hello import HelloMulticastUDPReceiver
from ros2doctor.verb.hello import HelloSubscriber
from ros2doctor.verb.hello import HelloVerb
from ros2doctor.verb.hello import SummaryTable
from std_msgs.msg import String


def _parser():
    parser = ArgumentParser()
    HelloVerb().add_arguments(parser, 'ros2 doctor hello')
    return parser


def _free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('', 0))
        return sock.getsockname()[1]


def test_topic_requires_a_name(capsys):
    with pytest.raises(SystemExit) as context:
        _parser().parse_args(['--topic'])
    assert context.value.code == 2
    assert 'expected one argument' in capsys.readouterr().err


@pytest.mark.parametrize('option, type_name', [
    ('--emit-period', 'float'),
    ('--print-period', 'float'),
    ('--port', 'int'),
    ('--ttl', 'int'),
])
def test_non_positive_values_are_rejected(option, type_name, capsys):
    with pytest.raises(SystemExit) as context:
        _parser().parse_args([option, '0'])
    assert context.value.code == 2
    assert f'value must be a positive {type_name}' in capsys.readouterr().err


@pytest.mark.skipif(
    not hasattr(socket, 'SO_REUSEPORT'), reason='SO_REUSEPORT is not available')
def test_receiver_stops_with_other_receivers_on_the_same_port():
    """Shut down a receiver while other processes listen on the same port."""
    port = _free_port()
    others = [HelloMulticastUDPReceiver(SummaryTable(), port=port) for _ in range(4)]
    receiver = HelloMulticastUDPReceiver(SummaryTable(), port=port)
    thread = threading.Thread(target=receiver.recv, daemon=True)
    try:
        thread.start()
        time.sleep(0.2)
        receiver.shutdown()
        thread.join(timeout=2.0)
        assert not thread.is_alive()
    finally:
        for other in others:
            other.shutdown()


def test_receiver_stops_after_timeout():
    receiver = HelloMulticastUDPReceiver(SummaryTable(), port=_free_port(), timeout=0.3)
    thread = threading.Thread(target=receiver.recv, daemon=True)
    try:
        start = time.monotonic()
        thread.start()
        thread.join(timeout=2.0)
        assert not thread.is_alive()
        assert time.monotonic() - start >= 0.3
    finally:
        receiver.shutdown()


def test_receiver_ignores_messages_without_hostname():
    port = _free_port()
    summary = SummaryTable()
    receiver = HelloMulticastUDPReceiver(summary, port=port, timeout=0.5)
    thread = threading.Thread(target=receiver.recv, daemon=True)
    try:
        thread.start()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(b'   ', ('127.0.0.1', port))
            sender.sendto(b"hello, it's me otherhost", ('127.0.0.1', port))
        thread.join(timeout=2.0)
        assert not thread.is_alive()
        assert summary._receive == {'otherhost': 1}
    finally:
        receiver.shutdown()


def test_receiver_counts_same_host_messages():
    port = _free_port()
    hostname = socket.gethostname()
    summary = SummaryTable()
    receiver = HelloMulticastUDPReceiver(summary, port=port, timeout=0.5)
    thread = threading.Thread(target=receiver.recv, daemon=True)
    try:
        thread.start()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(f"hello, it's me {hostname}".encode('utf-8'), ('127.0.0.1', port))
            sender.sendto(b"hello, it's me otherhost", ('127.0.0.1', port))
        thread.join(timeout=2.0)
        assert not thread.is_alive()
        assert summary._receive == {hostname: 1, 'otherhost': 1}
    finally:
        receiver.shutdown()


def test_subscriber_counts_same_host_and_other_host_messages():
    hostname = 'local-host'
    summary = SummaryTable()
    subscriber = HelloSubscriber(mock.MagicMock(), '/canyouhearme', summary)
    with mock.patch('socket.gethostname', return_value=hostname):
        subscriber._callback(String(data=f"hello, it's me {hostname}"))
        subscriber._callback(String(data="hello, it's me otherhost"))
        subscriber._callback(String(data='   '))
    assert summary._sub == {hostname: 1, 'otherhost': 1}


def test_summary_table_wait_for_local_round_trip():
    hostname = 'local-host'
    summary = SummaryTable()

    assert not summary.wait_for_local_round_trip(hostname, timeout=0.05)
    summary.increment_sub(hostname)
    assert not summary.wait_for_local_round_trip(hostname, timeout=0.05)

    timer = threading.Timer(0.05, summary.increment_receive, args=(hostname,))
    timer.start()
    try:
        assert summary.wait_for_local_round_trip(hostname, timeout=1.0)
    finally:
        timer.cancel()


def test_once_waits_for_emit_period_before_printing():
    hostname = 'local-host'
    summary = SummaryTable()
    args = _parser().parse_args(['--once'])
    node = mock.MagicMock()
    clock = mock.MagicMock()
    now = mock.MagicMock()
    now.__sub__.return_value = mock.MagicMock()
    now.__sub__.return_value.__gt__.return_value = False
    clock.now.return_value = now
    node.get_clock.return_value = clock

    emit_rate = mock.MagicMock()

    def sleep_and_receive_other_host():
        summary.increment_sub('otherhost')
        summary.increment_receive('otherhost')

    emit_rate.sleep.side_effect = sleep_and_receive_other_host
    node.create_rate.return_value = emit_rate

    direct_node_cm = mock.MagicMock()
    direct_node_cm.__enter__.return_value = node
    direct_node_cm.__exit__.return_value = False

    def publish_local():
        summary.increment_pub()
        summary.increment_sub(hostname)

    def send_local():
        summary.increment_send()
        summary.increment_receive(hostname)

    publisher = mock.MagicMock()
    publisher.publish.side_effect = publish_local
    sender = mock.MagicMock()
    sender.send.side_effect = send_local

    with mock.patch('socket.gethostname', return_value=hostname), \
            mock.patch('ros2doctor.verb.hello.DirectNode', return_value=direct_node_cm), \
            mock.patch('ros2doctor.verb.hello.HelloPublisher', return_value=publisher), \
            mock.patch('ros2doctor.verb.hello.HelloSubscriber'), \
            mock.patch('ros2doctor.verb.hello.HelloMulticastUDPSender', return_value=sender), \
            mock.patch('ros2doctor.verb.hello.HelloMulticastUDPReceiver'), \
            mock.patch('ros2doctor.verb.hello.SingleThreadedExecutor'), \
            mock.patch('ros2doctor.verb.hello.rclpy.ok', return_value=True):
        HelloVerb().main(args=args, summary_table=summary)

    emit_rate.sleep.assert_called_once_with()
    assert summary._sub == {hostname: 1, 'otherhost': 1}
    assert summary._receive == {hostname: 1, 'otherhost': 1}
