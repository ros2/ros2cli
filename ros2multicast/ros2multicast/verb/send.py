# Copyright 2018 Open Source Robotics Foundation, Inc.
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

from ros2multicast.api import send
from ros2multicast.verb import add_group_argument
from ros2multicast.verb import add_port_argument
from ros2multicast.verb import ttl_value
from ros2multicast.verb import VerbExtension


class SendVerb(VerbExtension):
    """Send a single UDP multicast packet."""

    def add_arguments(self, parser, cli_name):
        add_group_argument(parser)
        add_port_argument(parser)
        parser.add_argument(
            '--ttl', type=ttl_value,
            help='The multicast TTL, from 1 to 255 (the system default if not given)')

    def main(self, *, args):
        print('Sending one UDP multicast datagram...')
        try:
            send(b'Hello World!', group=args.group, port=args.port, ttl=args.ttl)
        except OSError as e:
            return f'Failed to send the datagram: {e}'
