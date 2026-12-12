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


from collections import defaultdict, OrderedDict
import functools
import math
import threading

import rclpy

from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor

from ros2cli.helpers import interactive_select
from ros2cli.node.direct import add_arguments as add_direct_node_arguments
from ros2cli.node.direct import DirectNode
from ros2cli.qos import add_qos_arguments
from ros2cli.qos import choose_qos

from ros2topic.api import get_msg_class
from ros2topic.api import get_topic_names
from ros2topic.api import get_topic_names_and_types
from ros2topic.api import positive_int
from ros2topic.api import TopicNameCompleter
from ros2topic.eval import base_eval_model, Expr
from ros2topic.verb import VerbExtension
from ros2topic.verb.echo import clear_terminal
from rosidl_runtime_py.convert import message_to_ordereddict

DEFAULT_WINDOW_SIZE = 10000


class HzVerb(VerbExtension):
    """Print the average receiving rate to screen."""

    def add_arguments(self, parser, cli_name):
        parser.description = (
            'Print the average receiving rate to screen.\n\n'
            'note:\n'
            '  This rate reflects the receiving rate on subscription, '
            'which might be affected by platform resources and QoS configuration, '
            "and may not exactly match the publisher's rate."
        )
        arg = parser.add_argument(
            'topic_name',
            nargs='*',
            help="Names of the ROS topic to listen to (e.g. '/chatter')")
        arg.completer = TopicNameCompleter(
            include_hidden_topics_key='include_hidden_topics')
        parser.add_argument(
            '--all', '-a',
            dest='all_topics', default=False, action='store_true',
            help='subscribe to all available topics')
        add_qos_arguments(parser, 'subscribe', 'sensor_data')
        parser.add_argument(
            '--acceptable-buffer-backends', metavar='BACKENDS',
            help='comma-separated buffer backend names to accept, or "any" for all installed '
                 'backends; names are normalized to lowercase and CPU is always acceptable '
                 '(default: CPU-only). Specifying this argument also enables message '
                 'deserialization for all incoming messages, regardless of whether they '
                 'contain CPU or non-CPU buffer data. Empty or CPU-only selections behave '
                 'as if this argument were omitted.')
        parser.add_argument(
            '--window', '-w',
            dest='window_size', type=positive_int, default=DEFAULT_WINDOW_SIZE,
            help='window size, in # of messages, for calculating rate '
                 '(default: %d)' % DEFAULT_WINDOW_SIZE, metavar='WINDOW')
        parser.add_argument(
            '--filter',
            dest='filter_expr', default=None,
            help='only measure messages matching the specified Python expression', metavar='EXPR')
        parser.add_argument(
            '--wall-time',
            dest='use_wtime', default=False, action='store_true',
            help='calculates rate using wall time which can be helpful'
                 ' when clock is not published during simulation')
        add_direct_node_arguments(parser)

    def main(self, *, args):
        return main(args)


def _setup_base_safe_eval():
    safe_eval_model = base_eval_model.clone()

    # extend base_eval_model
    safe_eval_model.nodes.extend(['Call', 'Attribute', 'List', 'Tuple', 'Dict', 'Set',
                                  'ListComp', 'DictComp', 'SetComp', 'comprehension',
                                  'Mult', 'Pow', 'boolop', 'mod', 'Invert',
                                  'Is', 'IsNot', 'FloorDiv', 'If', 'For'])

    # allow-list safe Python built-in functions
    safe_builtins = [
        'abs', 'all', 'any', 'bin', 'bool', 'chr', 'cmp', 'divmod', 'enumerate',
        'float', 'format', 'hex', 'id', 'int', 'isinstance', 'issubclass',
        'len', 'list', 'long', 'max', 'min', 'ord', 'pow', 'range', 'reversed',
        'round', 'slice', 'sorted', 'str', 'sum', 'tuple', 'type', 'unichr',
        'unicode', 'xrange', 'zip', 'filter', 'dict', 'set', 'next'
    ]

    safe_eval_model.allowed_functions.extend(safe_builtins)
    return safe_eval_model


def _get_nested_messages(msg_ordereddict):
    """List all message field names recursively."""
    all_attributes = []
    for (k, v) in msg_ordereddict.items():
        all_attributes.append(k)
        if type(v) is OrderedDict:
            nested_attrs = _get_nested_messages(v)
            all_attributes.extend(nested_attrs)
    return all_attributes


def _setup_safe_eval(safe_eval_model, msg_class, topic):
    # allow-list topic builtins, msg attributes
    topic_builtins = [i for i in dir(topic) if not i.startswith('_')]
    safe_eval_model.attributes.extend(topic_builtins)

    # recursively get all nested message attributes
    # msg_class in this case is a prototype that needs to be instantiated to get
    # an ordered dictionary of message fields
    msg_ordereddict = message_to_ordereddict(msg_class())
    msg_attributes = _get_nested_messages(msg_ordereddict)
    safe_eval_model.attributes.extend(msg_attributes)
    return safe_eval_model


def main(args):
    # Interactive selection if no topic name and not --all
    if not args.all_topics and not args.topic_name:
        with DirectNode(args) as node:
            topic_names = get_topic_names(
                node=node.node,
                include_hidden_topics=args.include_hidden_topics)

            if not topic_names:
                return 'No topics available to select from.'

            selected_topic = interactive_select(
                topic_names,
                prompt='Select topic for hz:')

            if selected_topic is None:
                return None

            args.topic_name = [selected_topic]

    if args.all_topics and args.topic_name:
        raise RuntimeError('Cannot specify both --all/-a and topic names')

    with DirectNode(args) as node:
        # Get all available topics at this moment
        if args.all_topics:
            topic_names_and_types = get_topic_names_and_types(
                node=node.node,
                include_hidden_topics=args.include_hidden_topics)
            topics = [name for name, _ in topic_names_and_types]
            if not topics:
                print('No topics available')
                return 0
            print(f'Subscribing to all {len(topics)} available topics...')
        else:
            topics = args.topic_name

        filter_expr = None
        # set up custom safe eval model for filter expression
        if args.filter_expr:
            safe_eval_model = _setup_base_safe_eval()
            for topic in topics:
                msg_class = get_msg_class(
                    node.node, topic, blocking=True, include_hidden_topics=True)
                if msg_class is None:
                    continue

                safe_eval_model = _setup_safe_eval(safe_eval_model, msg_class, topic)

            def expr_eval(expr):
                def eval_fn(m):
                    safe_expression = Expr(expr, model=safe_eval_model)
                    return eval(safe_expression.code)
                return eval_fn
            filter_expr = expr_eval(args.filter_expr)

        return _rostopic_hz(
            node.node, topics, qos_args=args, window_size=args.window_size,
            filter_expr=filter_expr, use_wtime=args.use_wtime,
            all_topics=args.all_topics,
            acceptable_buffer_backends=args.acceptable_buffer_backends)


class ROSTopicHz(object):
    """ROSTopicHz receives messages for a topic and computes frequency."""

    def __init__(self, node, window_size, filter_expr=None, use_wtime=False):
        self.lock = threading.Lock()
        self.last_printed_tn = 0
        self.msg_t0 = -1
        self.msg_tn = 0
        self.times = []
        self._last_printed_tn = defaultdict(int)
        self._msg_t0 = defaultdict(lambda: -1)
        self._msg_tn = defaultdict(int)
        self._times = defaultdict(list)
        self.filter_expr = filter_expr
        self.use_wtime = use_wtime

        self.window_size = window_size

        # Clock that has support for ROS time.
        self._clock = node.get_clock()

    def get_last_printed_tn(self, topic=None):
        if topic is None:
            return self.last_printed_tn
        return self._last_printed_tn[topic]

    def set_last_printed_tn(self, value, topic=None):
        if topic is None:
            self.last_printed_tn = value
        self._last_printed_tn[topic] = value

    def get_msg_t0(self, topic=None):
        if topic is None:
            return self.msg_t0
        return self._msg_t0[topic]

    def set_msg_t0(self, value, topic=None):
        if topic is None:
            self.msg_t0 = value
        self._msg_t0[topic] = value

    def get_msg_tn(self, topic=None):
        if topic is None:
            return self.msg_tn
        return self._msg_tn[topic]

    def set_msg_tn(self, value, topic=None):
        if topic is None:
            self.msg_tn = value
        self._msg_tn[topic] = value

    def get_times(self, topic=None):
        if topic is None:
            return self.times
        return self._times[topic]

    def set_times(self, value, topic=None):
        if topic is None:
            self.times = value
        self._times[topic] = value

    def callback_hz(self, m, topic=None):
        """
        Calculate interval time.

        :param m: Message instance
        :param topic: Topic name
        """
        # ignore messages that don't match filter
        if self.filter_expr is not None and not self.filter_expr(m):
            return
        with self.lock:
            # Uses ROS time as the default time source and Walltime only if requested
            curr_rostime = self._clock.now() if not self.use_wtime else \
                Clock(clock_type=ClockType.SYSTEM_TIME).now()

            # time reset
            if curr_rostime.nanoseconds == 0:
                if len(self.get_times(topic=topic)) > 0:
                    print('time has reset, resetting counters')
                    self.set_times([], topic=topic)
                return

            curr = curr_rostime.nanoseconds
            msg_t0 = self.get_msg_t0(topic=topic)
            if msg_t0 < 0 or msg_t0 > curr:
                self.set_msg_t0(curr, topic=topic)
                self.set_msg_tn(curr, topic=topic)
                self.set_times([], topic=topic)
            else:
                self.get_times(topic=topic).append(curr - self.get_msg_tn(topic=topic))
                self.set_msg_tn(curr, topic=topic)

            if len(self.get_times(topic=topic)) > self.window_size:
                self.get_times(topic=topic).pop(0)

    def get_hz(self, topic=None):
        """
        Calculate the average publishing rate.

        :param topic: topic name, ``list`` of ``str``
        :returns: tuple of stat results
            (rate, min_delta, max_delta, standard deviation, window number)
            None when waiting for the first message or there is no new one
        """
        if not self.get_times(topic=topic):
            return
        elif self.get_msg_tn(topic=topic) == self.get_last_printed_tn(topic=topic):
            return
        with self.lock:
            # Get frequency every one second
            times = self.get_times(topic=topic)
            n = len(times)
            mean = sum(times) / n
            rate = 1. / mean if mean > 0. else 0

            # std dev
            std_dev = math.sqrt(sum((x - mean)**2 for x in times) / n)

            # min and max
            max_delta = max(times)
            min_delta = min(times)

            self.set_last_printed_tn(self.get_msg_tn(topic=topic), topic=topic)

        return rate, min_delta, max_delta, std_dev, n

    def print_hz(self, topics=None, clear_screen=False):
        """Print the average publishing rate to screen."""

        def get_format_hz(stat):
            return stat[0] * 1e9, stat[1] * 1e-9, stat[2] * 1e-9, stat[3] * 1e-9, stat[4]

        # Clear screen if requested (useful when monitoring all topics)
        if clear_screen:
            clear_terminal()

        if len(topics) == 1:
            ret = self.get_hz(topics[0])
            if ret is None:
                return
            rate, min_delta, max_delta, std_dev, window = get_format_hz(ret)
            print('average rate: %.3f\n\tmin: %.3fs max: %.3fs std dev: %.5fs window: %s'
                  % (rate, min_delta, max_delta, std_dev, window))
            return

        # monitoring multiple topics' hz
        header = ['topic', 'rate', 'min_delta', 'max_delta', 'std_dev', 'window']
        stats = {h: [] for h in header}
        for topic in topics:
            hz_stat = self.get_hz(topic)
            if hz_stat is None:
                continue
            rate, min_delta, max_delta, std_dev, window = get_format_hz(hz_stat)
            stats['topic'].append(topic)
            stats['rate'].append('{:.3f}'.format(rate))
            stats['min_delta'].append('{:.3f}'.format(min_delta))
            stats['max_delta'].append('{:.3f}'.format(max_delta))
            stats['std_dev'].append('{:.5f}'.format(std_dev))
            stats['window'].append(str(window))
        if not stats['topic']:
            return
        print(_get_ascii_table(header, stats))


def _get_ascii_table(header, cols):
    # compose table with left alignment
    header_aligned = []
    col_widths = []
    for h in header:
        col_width = max(len(h), max(len(el) for el in cols[h]))
        col_widths.append(col_width)
        header_aligned.append(h.center(col_width))
        for i, el in enumerate(cols[h]):
            cols[h][i] = str(cols[h][i]).ljust(col_width)
    # sum of col and each 3 spaces width
    table_width = sum(col_widths) + 3 * (len(header) - 1)
    n_rows = len(cols[header[0]])
    body = '\n'.join('   '.join(cols[h][i] for h in header) for i in range(n_rows))
    table = '{header}\n{hline}\n{body}\n'.format(
        header='   '.join(header_aligned), hline='=' * table_width, body=body)
    return table


def _rostopic_hz(node, topics, qos_args, window_size=DEFAULT_WINDOW_SIZE, filter_expr=None,
                 use_wtime=False, all_topics=False, acceptable_buffer_backends=None):
    """
    Periodically print the publishing rate of a topic to console until shutdown.

    :param topics: list of topic names, ``list`` of ``str``
    :param qos_args: qos arguments used to pick the qos profile of the subscriber
    :param window_size: number of messages to average over, -1 for infinite, ``int``
    :param filter_expr: Python filter expression that is called with m, the message instance
    :param all_topics: whether all topics are being monitored, ``bool``
    :param acceptable_buffer_backends: acceptable buffer backend names, or "any"
    """
    if acceptable_buffer_backends is not None:
        backends = list(dict.fromkeys(
            backend.strip().lower() for backend in acceptable_buffer_backends.split(',')
            if backend.strip()))
        acceptable_buffer_backends = (
            ','.join(backends) if any(backend != 'cpu' for backend in backends) else None)

    # pause hz until topic is published
    rt = ROSTopicHz(node, window_size, filter_expr=filter_expr, use_wtime=use_wtime)
    topics_len = len(topics)
    topics_to_be_removed = []
    for topic in topics:
        msg_class = get_msg_class(
            node, topic, blocking=True, include_hidden_topics=True)

        if msg_class is None:
            topics_to_be_removed.append(topic)
            print('WARNING: failed to find message type for topic [%s]' % topic)
            continue

        qos_profile = choose_qos(node, topic_name=topic, qos_args=qos_args)

        subscription_options = {}
        if acceptable_buffer_backends is not None:
            subscription_options['acceptable_buffer_backends'] = acceptable_buffer_backends
        # Native buffers must be reconstructed through the typed take path.
        # A raw subscription only returns serialized bytes.
        node.create_subscription(
            msg_class,
            topic,
            functools.partial(rt.callback_hz, topic=topic),
            qos_profile,
            raw=filter_expr is None and acceptable_buffer_backends is None,
            **subscription_options)
        if topics_len > 1:
            print('Subscribed to [%s]' % topic)

    # remove the topics from the list if failed to find message type
    for topic in topics_to_be_removed:
        topics.remove(topic)
    if len(topics) == 0:
        node.destroy_node()
        rclpy.try_shutdown()
        return 1

    # The EventsExecutor dispatches subscription callbacks with far less
    # per-message overhead than the default executor, which otherwise caps the
    # rate hz can observe at a few kHz.
    executor = EventsExecutor()
    try:
        stop_printing = threading.Event()

        def thread_func():
            while rclpy.ok():
                rt.print_hz(topics, clear_screen=all_topics)
                if stop_printing.wait(1.0):
                    break

        print_thread = threading.Thread(target=thread_func)
        print_thread.start()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        stop_printing.set()
        print_thread.join()
    return 0
