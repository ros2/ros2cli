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

import pytest

from ros2interface.verb.show import _print_interface_line
from ros2interface.verb.show import InterfaceTextLine


@pytest.mark.parametrize('line_text,expected', [
    ('int32 value # trailing comment', 'int32 value'),
    ('int32 value  #  trailing comment', 'int32 value'),
    ('int32 value # value', 'int32 value'),
    ('int32 VALUE=1 # a constant', 'int32 VALUE=1'),
    ('int32 value', 'int32 value'),
])
def test_print_interface_line_without_comments(capsys, line_text, expected):
    line = InterfaceTextLine('test_pkg', 'Test', line_text)
    _print_interface_line(line, is_show_comments=False, indent_level=0)
    assert capsys.readouterr().out == expected + '\n'


def test_print_interface_line_with_comments(capsys):
    line = InterfaceTextLine('test_pkg', 'Test', 'int32 value # trailing comment')
    _print_interface_line(line, is_show_comments=True, indent_level=1)
    assert capsys.readouterr().out == '\tint32 value # trailing comment\n'
