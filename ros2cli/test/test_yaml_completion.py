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

import argparse

from ros2cli.yaml_completion import quote_yaml_prototype
from ros2cli.yaml_completion import YamlCompletionFinder


def _quote(completions, prequote=''):
    finder = YamlCompletionFinder(argparse.ArgumentParser())
    return finder.quote_completions(completions, prequote, None)


def test_multiline_prototype_not_escaped():
    prototype = quote_yaml_prototype(
        "x: 0.0\ny: 0.0\ntheta: 0.0\nname: ''\n")
    # Inner single quotes are escaped so the shell keeps them.
    assert prototype == "'x: 0.0\ny: 0.0\ntheta: 0.0\nname: '\\'''\\''\n'"
    assert _quote([prototype]) == [prototype]


def test_single_line_prototype_not_escaped():
    assert _quote(["'data: false'"]) == ["'data: false'"]


def test_prototype_with_dash_not_escaped():
    # Negative values and list items contain '-'; they must not turn
    # escaping back on for the prototype.
    prototype = "'x: -1.0\nvalues:\n- 0\n- 1\n'"
    assert _quote([prototype]) == [prototype]


def test_prototype_alongside_options():
    prototype = "'x: 0.0\ny: 0.0\n'"
    result = _quote(['-r', '--rate', prototype])
    assert result == ['-r', '--rate', prototype]


def test_prototype_after_opening_double_quote():
    # The user's double quote provides the quoting, so the prototype's
    # own single quotes are dropped instead of ending up in the value.
    assert _quote(["'data: false'"], prequote='"') == ['data: false']
    prototype = quote_yaml_prototype("x: 0.0\nname: ''\n")
    assert _quote([prototype], prequote='"') == ["x: 0.0\nname: ''\n"]


def test_prototype_after_opening_single_quote():
    assert _quote(["'data: false'"], prequote="'") == ['data: false']
    # Inner single quotes are escaped for the single-quoted context.
    prototype = quote_yaml_prototype("name: ''\n")
    assert _quote([prototype], prequote="'") == [r"name: '\'''\''" + '\n']


def test_non_prototype_completions_keep_default_quoting():
    assert _quote(['/my service']) == [r'/my\ service ']
    assert _quote(['std_srvs/SetBool']) == ['std_srvs/SetBool ']
