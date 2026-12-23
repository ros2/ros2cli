# Copyright 2026 Sony Corporation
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
from unittest.mock import MagicMock
from unittest.mock import patch

from ros2param.verb.get import GetVerb


def make_args(node_name=None, parameter_name=(), service_timeout=None):
    return argparse.Namespace(
        node_name=node_name, parameter_name=list(parameter_name),
        include_hidden_nodes=False, timeout=1, service_timeout=service_timeout)


def test_select_parameter_honors_service_timeout():
    pending = MagicMock()
    pending.done.return_value = False
    with patch('ros2param.verb.get.DirectNode'), \
            patch('ros2param.verb.get.call_list_parameters',
                  return_value=pending) as call_list_parameters:
        error = GetVerb()._select_parameter(make_args('/node', service_timeout=2.0))
    assert error == 'Unable to get parameters: service call timed out.'
    assert call_list_parameters.call_args.kwargs['timeout'] == 2.0


def test_leading_slash_is_a_node_name():
    with patch('ros2param.verb.get.NodeStrategy'), \
            patch('ros2param.verb.get.get_node_names') as get_node_names, \
            patch('ros2param.verb.get.wait_for_node', return_value=False):
        assert GetVerb().main(args=make_args('/nope')) == 'Node not found'
    get_node_names.assert_not_called()


def test_cancel_parameter_selection_is_an_error():
    response = MagicMock()
    response.result.return_value.result.names = ['param']
    with patch('ros2param.verb.get.NodeStrategy'), \
            patch('ros2param.verb.get.DirectNode'), \
            patch('ros2param.verb.get.get_node_names',
                  return_value=[MagicMock(full_name='/node')]), \
            patch('ros2param.verb.get.call_list_parameters', return_value=response), \
            patch('ros2param.verb.get.interactive_select', side_effect=['/node', None]):
        assert GetVerb().main(args=make_args()) == 'No parameter selected'
