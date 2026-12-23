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

import pytest

from ros2multicast.verb import receive as receive_verb
from ros2multicast.verb import send as send_verb


def _parse(verb_class, argv):
    parser = argparse.ArgumentParser()
    verb_class().add_arguments(parser, 'ros2')
    return parser.parse_args(argv)


@pytest.mark.parametrize('verb_class', [receive_verb.ReceiveVerb, send_verb.SendVerb])
def test_defaults(verb_class):
    args = _parse(verb_class, [])
    assert args.group == '225.0.0.1'
    assert args.port == 49150


@pytest.mark.parametrize('verb_class', [receive_verb.ReceiveVerb, send_verb.SendVerb])
@pytest.mark.parametrize('argv, expected', [
    (['--group', '224.0.0.0'], ('224.0.0.0', 49150)),
    (['--group', '239.255.255.255'], ('239.255.255.255', 49150)),
    (['--port', '1'], ('225.0.0.1', 1)),
    (['--port', '65535'], ('225.0.0.1', 65535)),
])
def test_valid_values(verb_class, argv, expected):
    args = _parse(verb_class, argv)
    assert (args.group, args.port) == expected


@pytest.mark.parametrize('verb_class', [receive_verb.ReceiveVerb, send_verb.SendVerb])
@pytest.mark.parametrize('argv, message', [
    (['--group', 'foo'], 'IPv4 multicast address'),
    (['--group', '1.2.3'], 'IPv4 multicast address'),
    (['--group', '10.0.0.1'], 'IPv4 multicast address'),
    (['--group', '240.0.0.1'], 'IPv4 multicast address'),
    (['--port', '0'], 'integer from 1 to 65535'),
    (['--port', '65536'], 'integer from 1 to 65535'),
    (['--port', 'abc'], 'integer from 1 to 65535'),
])
def test_invalid_values(capsys, verb_class, argv, message):
    with pytest.raises(SystemExit) as e:
        _parse(verb_class, argv)
    assert e.value.code == 2
    assert message in capsys.readouterr().err


@pytest.mark.parametrize('value', ['1', '128', '255'])
def test_valid_ttl(value):
    assert _parse(send_verb.SendVerb, ['--ttl', value]).ttl == int(value)


@pytest.mark.parametrize('value', ['0', '256', 'abc'])
def test_invalid_ttl(capsys, value):
    with pytest.raises(SystemExit):
        _parse(send_verb.SendVerb, ['--ttl', value])
    assert 'integer from 1 to 255' in capsys.readouterr().err


def _raise_os_error(*args, **kwargs):
    raise PermissionError(13, 'Permission denied')


def test_receive_error(monkeypatch):
    monkeypatch.setattr(receive_verb, 'receive', _raise_os_error)
    args = argparse.Namespace(group='225.0.0.1', port=80)
    rc = receive_verb.ReceiveVerb().main(args=args)
    assert rc == 'Failed to receive a datagram: [Errno 13] Permission denied'


def test_send_error(monkeypatch):
    monkeypatch.setattr(send_verb, 'send', _raise_os_error)
    args = argparse.Namespace(group='225.0.0.1', port=49150, ttl=None)
    rc = send_verb.SendVerb().main(args=args)
    assert rc == 'Failed to send the datagram: [Errno 13] Permission denied'
