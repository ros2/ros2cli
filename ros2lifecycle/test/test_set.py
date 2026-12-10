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
from contextlib import contextmanager
from unittest.mock import MagicMock
from unittest.mock import patch

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.msg import TransitionDescription

from ros2lifecycle.verb.set import SetVerb


@contextmanager
def _node(*args, **kwargs):
    yield MagicMock()


def _set(result):
    node_name = MagicMock()
    node_name.full_name = '/my_node'
    configure = TransitionDescription(
        transition=Transition(id=Transition.TRANSITION_CONFIGURE, label='configure'))
    args = Namespace(
        node_name='my_node', transition='configure',
        include_hidden_nodes=False, timeout=None)
    with patch('ros2lifecycle.verb.set.NodeStrategy', _node), \
            patch('ros2lifecycle.verb.set.DirectNode', _node), \
            patch('ros2lifecycle.verb.set.get_node_names', return_value=[node_name]), \
            patch('ros2lifecycle.verb.set.call_get_available_transitions',
                  return_value={'/my_node': [configure]}), \
            patch('ros2lifecycle.verb.set.call_change_states',
                  return_value={'/my_node': result}):
        return SetVerb().main(args=args)


def test_set_transition_successful(capsys):
    assert _set(True) is None
    assert capsys.readouterr().out == 'Transitioning successful\n'


def test_set_transition_failed(capsys):
    assert _set(False) == 'Transitioning failed'
    assert capsys.readouterr().out == ''


def test_set_transition_exception():
    assert _set(RuntimeError('boom')) == "Exception while calling service of node 'my_node': boom"


def test_set_node_not_found():
    args = Namespace(
        node_name='nope', transition='configure', include_hidden_nodes=False, timeout=None)
    with patch('ros2lifecycle.verb.set.NodeStrategy', _node), \
            patch('ros2lifecycle.verb.set.get_node_names', return_value=[]):
        assert SetVerb().main(args=args) == "Node '/nope' not found"
