# Copyright (c) 2008, Willow Garage, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the copyright holder nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# This file is originally from:
# https://github.com/ros/ros_comm/blob/6e5016f4b2266d8a60c9a1e163c4928b8fc7115e/tools/rostopic/src/rostopic/__init__.py

from argparse import ArgumentTypeError
import math

import rclpy

from rclpy.time import Time

from ros2cli.node.direct import add_arguments as add_direct_node_arguments
from ros2cli.node.direct import DirectNode
from ros2cli.qos import add_qos_arguments
from ros2cli.qos import choose_qos

from ros2topic.api import get_msg_class
from ros2topic.api import positive_int
from ros2topic.api import TopicNameCompleter
from ros2topic.verb import VerbExtension

DEFAULT_WINDOW_SIZE = 10000
DEFAULT_PRECISION = 3
# delays are measured in integer nanoseconds, so more than 9 decimal places of seconds is noise
MAX_PRECISION = 9
# std dev is always printed with at least this many decimal places
MIN_STD_DEV_PRECISION = 5


def precision_int(string):
    try:
        value = int(string)
    except ValueError:
        value = -1
    if not 0 <= value <= MAX_PRECISION:
        raise ArgumentTypeError(f'value must be an integer between 0 and {MAX_PRECISION}')
    return value


class DelayVerb(VerbExtension):
    """Display delay of topic from timestamp in header."""

    def add_arguments(self, parser, cli_name):
        arg = parser.add_argument(
            'topic_name',
            help='Topic name to calculate the delay for')
        arg.completer = TopicNameCompleter(
            include_hidden_topics_key='include_hidden_topics')
        add_qos_arguments(
            parser, 'subscribe', 'sensor_data',
            ' / compatible profile with running endpoints')
        parser.add_argument(
            '--acceptable-buffer-backends', metavar='BACKENDS',
            help='comma-separated buffer backend names to accept, or "any" for all installed '
                 'backends; names are normalized to lowercase and CPU is always acceptable '
                 '(default: CPU-only).')
        parser.add_argument(
            '--window', '-w', dest='window_size', type=positive_int, default=DEFAULT_WINDOW_SIZE,
            help='window size, in # of messages, for calculating the delay '
                 '(default: %d)' % DEFAULT_WINDOW_SIZE)
        parser.add_argument(
            '--precision', type=precision_int, default=DEFAULT_PRECISION,
            help='number of decimal places for average, minimum, and maximum delay, '
                 f'between 0 and {MAX_PRECISION} (default: %(default)s); std dev uses '
                 f'at least {MIN_STD_DEV_PRECISION}')
        add_direct_node_arguments(parser)

    def main(self, *, args):
        return main(args)


def main(args):
    with DirectNode(args) as node:
        qos_profile = choose_qos(node.node, topic_name=args.topic_name, qos_args=args)
        return _rostopic_delay(
            node.node, args.topic_name, qos_profile, window_size=args.window_size,
            precision=args.precision, acceptable_buffer_backends=args.acceptable_buffer_backends)


class ROSTopicDelay(object):
    """Receives messages for a topic and computes timestamp delay."""

    def __init__(self, node, window_size, precision=DEFAULT_PRECISION):
        import threading
        self.lock = threading.Lock()
        self.last_msg_tn = 0
        self.msg_t0 = -1.
        self.msg_tn = 0
        self.delays = []

        self.window_size = window_size
        self.precision = precision

        self._clock = node.get_clock()

    def callback_delay(self, msg):
        """
        Calculate delay time.

        :param msg: Message instance
        """
        if not hasattr(msg, 'header'):
            raise RuntimeError('msg does not have header')
        with self.lock:
            curr_rostime = self._clock.now()

            # time reset
            if curr_rostime.nanoseconds == 0:
                if len(self.delays) > 0:
                    print('time has reset, resetting counters')
                    self.delays = []
                return

            curr = curr_rostime.nanoseconds
            if self.msg_t0 < 0 or self.msg_t0 > curr:
                self.msg_t0 = curr
                self.msg_tn = curr
                self.delays = []
            else:
                # store the duration nanoseconds in self.delays
                duration = (curr_rostime - Time.from_msg(msg.header.stamp))
                self.delays.append(duration.nanoseconds)
                self.msg_tn = curr

            if len(self.delays) > self.window_size:
                self.delays.pop(0)

    def get_delay(self):
        """
        Calculate the average publishing delay.

        :returns: tuple of stat results
            (rate, min_delta, max_delta, standard deviation, window number)
            None when waiting for the first message or there is no new one
        """
        if self.msg_tn == self.last_msg_tn:
            return
        with self.lock:
            if not self.delays:
                return
            n = len(self.delays)

            mean = sum(self.delays) / n
            std_dev = math.sqrt(sum((x - mean)**2 for x in self.delays) / n)

            max_delta = max(self.delays)
            min_delta = min(self.delays)

            self.last_msg_tn = self.msg_tn
        return mean, min_delta, max_delta, std_dev, n

    def print_delay(self):
        """Print the average publishing delay to screen."""
        if not self.delays:
            return
        ret = self.get_delay()
        if ret is None:
            print('no new messages')
            return
        delay, min_delta, max_delta, std_dev, window = ret
        std_dev_precision = max(self.precision, MIN_STD_DEV_PRECISION)
        # convert nanoseconds to seconds when print
        print(
            f'average delay: {delay * 1e-9:.{self.precision}f}\n'
            f'\tmin: {min_delta * 1e-9:.{self.precision}f}s '
            f'max: {max_delta * 1e-9:.{self.precision}f}s '
            f'std dev: {std_dev * 1e-9:.{std_dev_precision}f}s window: {window}')


def _rostopic_delay(
    node,
    topic,
    qos_profile,
    window_size=DEFAULT_WINDOW_SIZE,
    precision=DEFAULT_PRECISION,
    acceptable_buffer_backends=None
):
    """
    Periodically print the publishing delay of a topic to console until shutdown.

    :param topic: topic name, ``str``
    :param qos_profile: qos profile of the subscriber
    :param window_size: number of messages to average over, ``unsigned_int``
    :param precision: number of decimal places for average/minimum/maximum delay, ``int`` in [0, 9]
    :param blocking: pause delay until topic is published, ``bool``
    :param acceptable_buffer_backends: acceptable buffer backend names, or "any"
    """
    if acceptable_buffer_backends is not None:
        backends = list(dict.fromkeys(
            backend.strip().lower() for backend in acceptable_buffer_backends.split(',')
            if backend.strip()))
        acceptable_buffer_backends = (
            ','.join(backends) if any(backend != 'cpu' for backend in backends) else None)

    # pause hz until topic is published
    msg_class = get_msg_class(node, topic, blocking=True, include_hidden_topics=True)

    if msg_class is None:
        node.destroy_node()
        return 1

    subscription_options = {}
    if acceptable_buffer_backends is not None:
        subscription_options['acceptable_buffer_backends'] = acceptable_buffer_backends

    rt = ROSTopicDelay(node, window_size, precision=precision)
    node.create_subscription(
        msg_class,
        topic,
        rt.callback_delay,
        qos_profile,
        **subscription_options)

    timer = node.create_timer(1, rt.print_delay)
    while rclpy.ok():
        rclpy.spin_once(node)

    node.destroy_timer(timer)
    node.destroy_node()
    rclpy.shutdown()
    return 0
