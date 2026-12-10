# Copyright 2019 Canonical Ldt.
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

from ros2interface.api import interface_to_yaml
from ros2interface.api import type_completer
from ros2interface.verb import VerbExtension
from rosidl_runtime_py import get_interfaces


class ProtoVerb(VerbExtension):
    """Output an interface prototype."""

    def add_arguments(self, parser, cli_name):
        arg = parser.add_argument(
                'type',
                help="Show an interface definition (e.g. 'example_interfaces/msg/String')")
        arg.completer = type_completer
        parser.add_argument(
            '--no-quotes', action='store_true',
            help='Print the prototype without the outer quotes')

    def main(self, *, args):
        parts = args.type.split('/')
        if len(parts) != 3:
            return f"Invalid name '{args.type}'. Expected three parts separated by '/'"
        package_name, interface_kind, interface_name = parts
        try:
            interfaces = get_interfaces([package_name])
        except LookupError as e:
            return str(e)
        if f'{interface_kind}/{interface_name}' not in interfaces[package_name]:
            return (
                f"Interface '{interface_kind}/{interface_name}' "
                f"not found in package '{package_name}'")

        yaml = interface_to_yaml(args.type)

        if args.no_quotes is True:
            print(yaml)
        else:
            print('"' + yaml + '"')
