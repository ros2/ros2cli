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
from types import SimpleNamespace
from unittest.mock import call
from unittest.mock import MagicMock
from unittest.mock import patch

import pytest
from ros2param.api import load_parameter_file
from ros2param.verb.load import LoadVerb


def _args(**kwargs):
    values = {
        'node_name': None,
        'parameter_file': None,
        'all_nodes': 'params.yaml',
        'no_use_wildcard': False,
        'include_hidden_nodes': False,
        'timeout': 1,
        'service_timeout': None,
    }
    values.update(kwargs)
    return SimpleNamespace(**values)


def _run_wait_for_once(predicate, timeout):
    return predicate()


@pytest.mark.parametrize('argv', [
    ['/my_node', '--no-use-wildcard', 'params.yaml'],
    ['--no-use-wildcard', '/my_node', 'params.yaml'],
    ['/my_node', 'params.yaml', '--no-use-wildcard'],
])
def test_parser_preserves_single_node_argument_order(argv):
    parser = argparse.ArgumentParser()
    LoadVerb().add_arguments(parser, 'ros2 param load')

    args = parser.parse_args(argv)

    assert args.node_name == '/my_node'
    assert args.parameter_file == 'params.yaml'
    assert args.all_nodes is None
    assert args.no_use_wildcard


@pytest.mark.parametrize('argv', [
    ['--all-nodes', 'params.yaml'],
    ['--no-use-wildcard', '--all-nodes', 'params.yaml'],
    ['--all-nodes', 'params.yaml', '--timeout', '3'],
])
def test_parser_accepts_explicit_all_nodes(argv):
    parser = argparse.ArgumentParser()
    LoadVerb().add_arguments(parser, 'ros2 param load')

    args = parser.parse_args(argv)

    assert args.node_name is None
    assert args.parameter_file is None
    assert args.all_nodes == 'params.yaml'


@pytest.mark.parametrize('argv', [
    [],
    ['--all-nodes'],
    ['--all-nodes', 'params.yaml', '/node', 'other.yaml'],
])
def test_parser_rejects_missing_or_conflicting_targets(argv):
    parser = argparse.ArgumentParser()
    LoadVerb().add_arguments(parser, 'ros2 param load')

    with pytest.raises(SystemExit):
        parser.parse_args(argv)


def test_named_node_requires_file_before_discovery():
    parser = argparse.ArgumentParser()
    verb = LoadVerb()
    verb.add_arguments(parser, 'ros2 param load')
    args = parser.parse_args(['/my_node'])

    with patch('ros2param.verb.load.NodeStrategy') as strategy:
        assert verb.main(args=args) == 'parameter_file is required when loading a named node'
    strategy.assert_not_called()


def test_single_node_preserves_load_call():
    args = _args(node_name='/my_node', parameter_file='params.yaml',
                 all_nodes=None, no_use_wildcard=True, service_timeout=2.0)
    direct = MagicMock()
    with patch('ros2param.verb.load.NodeStrategy'), \
            patch('ros2param.verb.load.DirectNode') as context, \
            patch('ros2param.verb.load.wait_for_node', return_value=True), \
            patch('ros2param.verb.load.load_parameter_file') as load:
        context.return_value.__enter__.return_value = direct
        assert LoadVerb().main(args=args) is None
    load.assert_called_once_with(
        node=direct, node_name='/my_node', parameter_file='params.yaml',
        use_wildcard=False, timeout=2.0)


@pytest.mark.parametrize('failure', [None, RuntimeError('parameter services unavailable'), False])
def test_loads_parameter_file_for_all_matching_nodes(failure, capsys):
    args = _args(timeout=3)
    strategy = MagicMock()
    strategy.daemon_node = MagicMock()
    strategy_context = MagicMock()
    strategy_context.__enter__.return_value = strategy
    strategy_context.__exit__.return_value = False
    direct = MagicMock()
    direct_context = MagicMock()
    direct_context.__enter__.return_value = direct
    direct_context.__exit__.return_value = False

    discovered_nodes = [
        SimpleNamespace(full_name='/first'),
        SimpleNamespace(full_name='/second'),
        SimpleNamespace(full_name='/unmatched'),
    ]

    def parse_parameter_file(parameter_file, use_wildcard, target_nodes=None):
        if target_nodes == ['/unmatched']:
            # Per-node matching must not depend on the text of this error.
            raise RuntimeError('no parameters selected')
        return {'parameter': object()}

    with patch('ros2param.verb.load.NodeStrategy', return_value=strategy_context), \
            patch('ros2param.verb.load.DirectNode', return_value=direct_context), \
            patch('ros2param.verb.load.get_node_names', return_value=discovered_nodes), \
            patch(
                'ros2param.verb.load.parameter_dict_from_yaml_file',
                side_effect=parse_parameter_file
            ), \
            patch(
                'ros2param.verb.load.wait_for', side_effect=_run_wait_for_once
            ) as wait_for, \
            patch('ros2param.verb.load.load_parameter_file') as load_parameter_file:
        load_parameter_file.side_effect = [True if failure is None else failure, True]
        result = LoadVerb().main(args=args)

    assert result == (None if failure is None else 1)
    if isinstance(failure, RuntimeError):
        assert '/first: parameter services unavailable' in capsys.readouterr().err
    assert wait_for.call_args.args[1] == 3
    assert load_parameter_file.call_args_list == [
        call(
            node=direct, node_name='/first', parameter_file='params.yaml',
            use_wildcard=True, timeout=None, include_node_name=True),
        call(
            node=direct, node_name='/second', parameter_file='params.yaml',
            use_wildcard=True, timeout=None, include_node_name=True),
    ]


def test_returns_error_when_no_running_node_matches_file():
    args = _args()
    strategy = MagicMock()
    strategy.daemon_node = MagicMock()
    strategy_context = MagicMock()
    strategy_context.__enter__.return_value = strategy
    strategy_context.__exit__.return_value = False

    def parse_parameter_file(parameter_file, use_wildcard, target_nodes=None):
        if target_nodes is not None:
            raise RuntimeError('no parameters selected')
        return {'parameter': object()}

    with patch('ros2param.verb.load.NodeStrategy', return_value=strategy_context), \
            patch(
                'ros2param.verb.load.get_node_names',
                return_value=[SimpleNamespace(full_name='/unmatched')]
            ), \
            patch(
                'ros2param.verb.load.parameter_dict_from_yaml_file',
                side_effect=parse_parameter_file
            ), \
            patch('ros2param.verb.load.wait_for', side_effect=_run_wait_for_once):
        result = LoadVerb().main(args=args)

    assert result == 'No matching nodes found'


@pytest.mark.parametrize('include_node_name', [False, True])
@pytest.mark.parametrize('successful', [False, True])
def test_load_results_identify_node_and_report_failure(include_node_name, successful, capsys):
    client = MagicMock()
    client.wait_for_services.return_value = True
    future = client.load_parameter_file.return_value
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(results=[
        SimpleNamespace(successful=True, reason=''),
        SimpleNamespace(successful=successful, reason='' if successful else 'rejected'),
    ])
    parameters = {
        'first': SimpleNamespace(name='first'),
        'second': SimpleNamespace(name='second'),
    }
    with patch('ros2param.api.AsyncParameterClient', return_value=client), \
            patch('ros2param.api.parameter_dict_from_yaml_file', return_value=parameters), \
            patch('ros2param.api.rclpy.spin_until_future_complete'):
        result = load_parameter_file(
            node=MagicMock(), node_name='/target', parameter_file='params.yaml',
            use_wildcard=True, include_node_name=include_node_name)
    assert result is successful
    prefix = '/target: ' if include_node_name else ''
    captured = capsys.readouterr()
    expected = f'{prefix}Set parameter first successful\n'
    if successful:
        expected += f'{prefix}Set parameter second successful\n'
        assert not captured.err
    else:
        assert captured.err == f'{prefix}Set parameter second failed: rejected\n'
    assert captured.out == expected
