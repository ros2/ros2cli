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

from ros2cli.node.strategy import add_arguments
from ros2cli.node.strategy import NodeStrategy

from ros2component.api import _capitalize_first
from ros2component.api import container_node_name_completer
from ros2component.api import find_container_node_names
from ros2component.api import unload_component_from_container
from ros2component.verb import VerbExtension

from ros2node.api import get_absolute_node_name
from ros2node.api import get_node_names


class UnloadVerb(VerbExtension):
    """Unload a component from a container node."""

    def add_arguments(self, parser, cli_name):
        add_arguments(parser)
        argument = parser.add_argument(
            'container_node_name', help='Container node name to unload component from'
        )
        argument.completer = container_node_name_completer
        argument = parser.add_argument(
            'component_uid', type=int, nargs='+', help='Unique ID of the component to be unloaded'
        )
        parser.add_argument(
            '-q', '--quiet', action='store_true', default=False,
            help='Only print component unique IDs')
        parser.add_argument(
            '--timeout', metavar='N', type=float,
            help='Maximum time to wait for unloading component in seconds '
                 '(default: waits indefinitely)')

    def main(self, *, args):
        args.container_node_name = get_absolute_node_name(args.container_node_name)
        with NodeStrategy(args) as node:
            container_node_names = find_container_node_names(
                node=node, node_names=get_node_names(node=node)
            )
            if args.container_node_name not in [n.full_name for n in container_node_names]:
                return "Unable to find container node '" + args.container_node_name + "'"
            for uid, error, reason in unload_component_from_container(
                node=node, remote_container_node_name=args.container_node_name,
                component_uids=args.component_uid, timeout=args.timeout
            ):
                if error:
                    return "Failed to unload component {} from '{}' container node\n    {}".format(
                        uid, args.container_node_name, _capitalize_first(reason)
                    )
                if not args.quiet:
                    print("Unloaded component {} from '{}' container node".format(
                        uid, args.container_node_name
                    ))
                else:
                    print(uid)
