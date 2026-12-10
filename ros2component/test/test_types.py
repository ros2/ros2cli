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

from argparse import Namespace
from unittest.mock import patch

from ros2component.verb.types import TypesVerb


def test_types_sorted_by_package(capsys):
    with patch('ros2component.verb.types.get_registered_component_types') as get_types:
        get_types.return_value = [
            ('pkg_b', ['pkg_b::B']),
            ('pkg_a', ['pkg_a::A2', 'pkg_a::A1']),
        ]
        assert TypesVerb().main(args=Namespace(package_name=None)) is None
    assert capsys.readouterr().out == 'pkg_a\n  pkg_a::A2\n  pkg_a::A1\npkg_b\n  pkg_b::B\n'


def test_types_package_without_components(capsys):
    with patch('ros2component.verb.types.get_package_names') as get_package_names:
        get_package_names.return_value = ['std_msgs']
        assert TypesVerb().main(args=Namespace(package_name='std_msgs')) is None
    assert capsys.readouterr().out == ''


def test_capitalize_first():
    from ros2component.api import _capitalize_first

    assert _capitalize_first('no node found with unique_id: 99') == \
        'No node found with unique_id: 99'
    assert _capitalize_first('Failed to find class MyPlugin') == 'Failed to find class MyPlugin'
    assert _capitalize_first('') == ''
