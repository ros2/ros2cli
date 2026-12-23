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

import pytest

from ros2node.verb import list as list_verb

GRAPH = [
    ('talker', '/'),
    ('_ros2cli_daemon_0_1234', '/'),
    ('_ros2cli_4321', '/'),
]


class FakeDirectNode:

    def get_fully_qualified_name(self):
        return '/_ros2cli_4321'


class FakeDaemonNode:
    pass


def make_strategy(use_daemon):
    class FakeNodeStrategy:

        def __init__(self, args):
            self.daemon_node = FakeDaemonNode() if use_daemon else None
            self._direct_node = None if use_daemon else FakeDirectNode()

        @property
        def direct_node(self):
            assert self._direct_node is not None, 'must not create a direct node'
            return self._direct_node

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def get_node_names_and_namespaces(self):
            return GRAPH

    return FakeNodeStrategy


@pytest.mark.parametrize('use_daemon', [True, False])
def test_own_node_is_not_listed(monkeypatch, capsys, use_daemon):
    monkeypatch.setattr(list_verb, 'NodeStrategy', make_strategy(use_daemon))
    args = Namespace(all=True, count_nodes=False)
    list_verb.ListVerb().main(args=args)

    expected = ['/_ros2cli_daemon_0_1234', '/talker']
    if use_daemon:
        # The node of another command is listed.
        expected.insert(0, '/_ros2cli_4321')
    assert capsys.readouterr().out.splitlines() == expected


def test_own_node_is_not_counted(monkeypatch, capsys):
    monkeypatch.setattr(list_verb, 'NodeStrategy', make_strategy(False))
    args = Namespace(all=True, count_nodes=True)
    list_verb.ListVerb().main(args=args)

    assert capsys.readouterr().out.splitlines() == ['2']
