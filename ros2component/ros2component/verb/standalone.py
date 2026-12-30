# Copyright 2019 Open Source Robotics Foundation, Inc.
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

import platform
import signal
import uuid

from rclpy.exceptions import InvalidNodeNameException
from rclpy.validate_node_name import validate_node_name

from ros2cli.node.direct import DirectNode
from ros2cli.node.strategy import add_arguments

from ros2component.api import add_component_arguments
from ros2component.api import load_component_into_container
from ros2component.api import run_standalone_container
from ros2component.verb import VerbExtension


class StandaloneVerb(VerbExtension):
    """Run a component into its own standalone container node."""

    def add_arguments(self, parser, cli_name):
        add_arguments(parser)
        add_component_arguments(parser)
        parser.add_argument(
            '-c', '--container-node-name',
            default='standalone_container_' + uuid.uuid4().hex[:12],
            help='Name of the standalone container node to be run'
        )
        parser.add_argument(
            '--executor-type',
            choices=['single-threaded', 'multi-threaded', 'events-cbg'],
            default=None,
            help='Executor used by the standalone container '
                 "(default: the container's default, single-threaded)"
        )
        parser.add_argument(
            '--isolated', action='store_true',
            help='Give each component in the container its own executor'
        )

    def main(self, *, args):
        try:
            validate_node_name(args.container_node_name)
        except InvalidNodeNameException as ex:
            return str(ex).replace('Invalid node name', 'Invalid container node name', 1)

        container = run_standalone_container(
            container_node_name=args.container_node_name,
            executor_type=args.executor_type, isolated=args.isolated)

        def interrupt_container():
            if container.poll() is not None:
                return
            if platform.system() == 'Windows':
                container.send_signal(signal.CTRL_C_EVENT)
            else:
                container.send_signal(signal.SIGINT)

        if platform.system() != 'Windows':
            # Forward signals to the container, so that it stops with this process.
            def forward_signal(sig, frame):
                if container.poll() is None:
                    container.send_signal(sig)
                raise KeyboardInterrupt()
            signal.signal(signal.SIGINT, forward_signal)
            signal.signal(signal.SIGTERM, forward_signal)

        error = None
        try:
            with DirectNode(args) as node:
                load_component_into_container(
                    node=node, remote_container_node_name=args.container_node_name,
                    package_name=args.package_name, plugin_name=args.plugin_name,
                    node_name=args.node_name, node_namespace=args.node_namespace,
                    log_level=args.log_level, remap_rules=args.remap_rules,
                    parameters=args.parameters, extra_arguments=args.extra_arguments
                )
        except RuntimeError as ex:
            # In case the component fails to load, stop the container.
            error = str(ex)
            interrupt_container()
        except KeyboardInterrupt:
            interrupt_container()

        while container.returncode is None:
            try:
                container.communicate()
            except KeyboardInterrupt:
                # the subprocess will also receive the signal and should shut down
                # therefore we continue here until the process has finished
                pass
        if error is not None:
            return error
        if container.returncode < 0:
            # exit like a shell does for a process terminated by a signal
            return 128 - container.returncode
        return container.returncode
