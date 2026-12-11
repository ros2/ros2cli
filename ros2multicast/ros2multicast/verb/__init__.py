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

from argparse import ArgumentTypeError
import ipaddress

from ros2cli.plugin_system import PLUGIN_SYSTEM_VERSION
from ros2cli.plugin_system import satisfies_version

from ros2multicast.api import DEFAULT_GROUP
from ros2multicast.api import DEFAULT_PORT


def positive_int(string):
    try:
        value = int(string)
    except ValueError:
        value = -1
    if value <= 0:
        raise ArgumentTypeError('value must be a positive integer')
    return value


def int_in_range(minimum, maximum):
    def checker(string):
        try:
            value = int(string)
        except ValueError:
            value = None
        if value is None or not minimum <= value <= maximum:
            raise ArgumentTypeError(
                f'value must be an integer from {minimum} to {maximum}')
        return value
    return checker


port_number = int_in_range(1, 65535)
ttl_value = int_in_range(1, 255)


def multicast_group(string):
    try:
        is_multicast = ipaddress.IPv4Address(string).is_multicast
    except ValueError:
        is_multicast = False
    if not is_multicast:
        raise ArgumentTypeError(
            'value must be an IPv4 multicast address, from 224.0.0.0 to 239.255.255.255')
    return string


def add_group_argument(parser):
    parser.add_argument(
        '--group', type=multicast_group, default=DEFAULT_GROUP,
        help=f'The multicast group address (default: {DEFAULT_GROUP})')


def add_port_argument(parser):
    parser.add_argument(
        '--port', type=port_number, default=DEFAULT_PORT,
        help=f'The multicast port (default: {DEFAULT_PORT})')


class VerbExtension:
    """
    The extension point for 'multicast' verb extensions.

    The following properties must be defined:
    * `NAME` (will be set to the entry point name)

    The following methods must be defined:
    * `main`

    The following methods can be defined:
    * `add_arguments`
    """

    NAME = None
    EXTENSION_POINT_VERSION = '0.1'

    def __init__(self):
        super(VerbExtension, self).__init__()
        satisfies_version(PLUGIN_SYSTEM_VERSION, '^0.1')

    def add_arguments(self, parser, cli_name):
        pass

    def main(self, *, args):
        raise NotImplementedError()
