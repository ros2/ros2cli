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

from ros2multicast.verb import receive as receive_verb


@pytest.mark.parametrize('data, expected', [
    (b'Hello World!', "'Hello World!'"),
    (b'\xc2\xa1hola!', "'\xa1hola!'"),
    (b'RTPS\x02\x03\xdc\xff', r"b'RTPS\x02\x03\xdc\xff'"),
])
def test_received_data_is_printed(monkeypatch, capsys, data, expected):
    def fake_receive(*, group, port):
        return data, ('192.168.1.10', 56504)

    monkeypatch.setattr(receive_verb, 'receive', fake_receive)

    args = Namespace(group='225.0.0.1', port=49150)
    assert receive_verb.ReceiveVerb().main(args=args) is None

    lines = capsys.readouterr().out.splitlines()
    assert lines == [
        'Waiting for UDP multicast datagram...',
        f'Received from 192.168.1.10:56504: {expected}',
    ]
