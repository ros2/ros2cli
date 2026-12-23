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

import argparse
import os
import sys
import typing

from ament_index_python.packages import \
    get_package_share_directory, \
    PackageNotFoundError
from ament_index_python.resources import get_resource
from ros2cli.helpers import interactive_select
from ros2interface.api import get_all_interface_names
from ros2interface.api import type_completer
from ros2interface.verb import VerbExtension
from rosidl_adapter.parser import \
    ACTION_REQUEST_RESPONSE_SEPARATOR, \
    Constant, \
    Field, \
    MessageSpecification, \
    parse_message_string, \
    SERVICE_REQUEST_RESPONSE_SEPARATOR


class InterfaceTextLine:
    """A convenience class for a single text line in an interface file."""

    def __init__(
        self,
        pkg_name: str,
        msg_name: str,
        line_text: str,
    ):
        if line_text in (SERVICE_REQUEST_RESPONSE_SEPARATOR, ACTION_REQUEST_RESPONSE_SEPARATOR):
            msg_spec = None
        else:
            msg_spec = parse_message_string(
                pkg_name=pkg_name,
                msg_name=msg_name,
                message_string=line_text,
            )
            if len(msg_spec.fields) > 1:
                raise ValueError("'line_text' must be only one line")
        self._msg_spec: typing.Optional[MessageSpecification] = msg_spec
        self._raw_line_text = line_text

    def __str__(self) -> str:
        return self._raw_line_text

    def is_comment(self) -> bool:
        return self._raw_line_text.lstrip().startswith('#')

    def is_trailing_comment(self) -> bool:
        return (
            self._is_field_trailing_comment()
            or self._is_constant_trailing_comment()
        )

    def _is_field_trailing_comment(self) -> bool:
        return self._field and self._field.annotations['comment']

    def _is_constant_trailing_comment(self) -> bool:
        return self._constant and self._constant.annotations['comment']

    @property
    def nested_type(self) -> typing.Optional[str]:
        if self._field and self._is_nested():
            interface_type: str = str(self._field.type)
            if self._field.type.is_array:
                interface_type = interface_type[:interface_type.find('[')]
            return interface_type.replace('/', '/msg/')

    @property
    def trailing_comment(self) -> typing.Optional[str]:
        if self._is_field_trailing_comment():
            return self._field.annotations['comment'][0]
        elif self._is_constant_trailing_comment():
            return self._constant.annotations['comment'][0]
        else:
            return None

    @property
    def _field(self) -> typing.Optional[Field]:
        if self._msg_spec and self._msg_spec.fields:
            return self._msg_spec.fields[0]

    @property
    def _constant(self) -> typing.Optional[Constant]:
        if self._msg_spec and self._msg_spec.constants:
            return self._msg_spec.constants[0]

    def _is_nested(self) -> bool:
        if self._msg_spec and self._msg_spec.fields:
            return '/' in str(self._field.type)
        else:
            return False


def _get_interface_lines(interface_identifier: str) -> typing.Iterable[InterfaceTextLine]:
    parts: typing.List[str] = interface_identifier.split('/')
    if len(parts) != 3:
        raise ValueError(
            f"Invalid name '{interface_identifier}'. Expected three parts separated by '/'"
        )
    pkg_name, msg_type, msg_name = parts

    try:
        share_dir = get_package_share_directory(pkg_name)
    except PackageNotFoundError:
        raise LookupError(f"Unknown package '{pkg_name}'")

    interfaces, _ = get_resource('rosidl_interfaces', pkg_name)
    interfaces = interfaces.splitlines()

    interface = [f for f in interfaces if os.path.basename(f) == msg_name + '.' + msg_type]
    if len(interface) == 0:
        raise LookupError(
            f"Interface '{msg_type}/{msg_name}' not found in package '{pkg_name}'"
        )

    file_path = os.path.join(share_dir, interface[0])
    with open(file_path) as file_handler:
        for line in file_handler:
            yield InterfaceTextLine(
                pkg_name=pkg_name,
                msg_name=msg_name,
                line_text=line.rstrip(),
            )


def _print_interface_line(
    line: InterfaceTextLine,
    is_show_comments: bool,
    indent_level: int
):
    text = str(line)
    if not is_show_comments:
        if not text or line.is_comment():
            return
        elif line.is_trailing_comment():
            comment_start_idx = text.rfind(line.trailing_comment)
            text = text[:text.rfind('#', 0, comment_start_idx)].rstrip()
    if text:
        indent_string = indent_level * '\t'
        print(f'{indent_string}{text}')
    else:
        print()


def _show_interface(
    interface_identifier: str,
    is_show_comments: bool = False,
    is_show_nested_comments: bool = False,
    indent_level: int = 0
):
    for line in _get_interface_lines(interface_identifier):

        _print_interface_line(
            line, is_show_comments=is_show_comments, indent_level=indent_level)

        if line.nested_type:
            _show_interface(
                line.nested_type,
                is_show_comments=is_show_nested_comments,
                is_show_nested_comments=is_show_nested_comments,
                indent_level=indent_level+1,
            )


class ReadStdinPipe(argparse.Action):
    """Get argument from stdin pipe."""

    def __call__(self, parser, namespace, values, option_string=None):
        if values == '-':
            if sys.stdin.isatty():
                parser.error('expected stdin pipe')
            values = sys.stdin.readline().strip()
            if not values:
                parser.error('the passed value is empty')
        setattr(namespace, self.dest, values)


class ShowVerb(VerbExtension):
    """Output the interface definition."""

    def add_arguments(self, parser, cli_name):
        comment_group = parser.add_mutually_exclusive_group()
        comment_group.add_argument(
            '--all-comments',
            default=False, action='store_true',
            help='Show all comments, including for nested interface definitions'
        )
        comment_group.add_argument(
            '--no-comments',
            default=False, action='store_true',
            help='Show no comments or whitespace'
        )

        arg = parser.add_argument(
            'type',
            nargs='?',
            action=ReadStdinPipe,
            help="Show an interface definition (e.g. 'example_interfaces/msg/String'). "
                 'If not provided, an interactive selection will be shown. '
                 "Passing '-' reads the argument from stdin (e.g. "
                 "'ros2 topic type /chatter | ros2 interface show -').")
        arg.completer = type_completer

    def main(self, *, args):
        # If no type provided, launch interactive selection
        if args.type is None:
            interface_types = get_all_interface_names()

            if not interface_types:
                return 'No interfaces available to select from.'

            selected_type = interactive_select(
                interface_types,
                prompt='Select interface to show:')

            if selected_type is None:
                return 'No interface selected'

            args.type = selected_type

        try:
            _show_interface(
                args.type,
                is_show_comments=not args.no_comments,
                is_show_nested_comments=args.all_comments,
            )
        except (ValueError, LookupError) as e:
            return str(e)
