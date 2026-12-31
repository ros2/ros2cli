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

import sys

from ros2cli.helpers import is_security_enabled
from ros2cli.node.daemon import check_daemon_environment
from ros2cli.node.daemon import DaemonNode
from ros2cli.node.daemon import spawn_daemon
from ros2cli.verb.daemon import VerbExtension


class StartVerb(VerbExtension):
    """Start the daemon if it isn't running."""

    def add_arguments(self, parser, cli_name):
        parser.add_argument(
            '--debug', '-d', action='store_true',
            help='Print debug messages')
        parser.add_argument(
            '--timeout', metavar='N', type=int, default=2 * 60 * 60,
            help='Shut down the daemon after N seconds of inactivity. '
                 'A negative value disables the timeout, so the daemon '
                 'runs until explicitly stopped.')

    def main(self, *, args):
        if spawn_daemon(
            args, timeout=10.0, debug=args.debug,
            inactivity_timeout=args.timeout
        ):
            print('The daemon has been started')
            if is_security_enabled():
                print(
                    'Warning: ROS_SECURITY_ENABLE is true, so the daemon runs '
                    'with the security enclave of this shell and answers graph '
                    'queries from any local process. ros2 commands run with '
                    'security enabled do not use the daemon.',
                    file=sys.stderr)
        else:
            print('The daemon is already running')
            with DaemonNode(args) as node:
                if node.connected:
                    check_daemon_environment(node)
