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
from unittest.mock import patch

from ros2topic.verb.pub import PubVerb


def test_pub_stdin(capsys):
    parser = argparse.ArgumentParser()
    verb = PubVerb()
    verb.add_arguments(parser, 'ros2 topic pub')
    args = parser.parse_args([
        '--stdin', '--once', '-w', '0', '/test_pub_stdin', 'std_msgs/msg/Bool'])
    with patch('ros2topic.verb.pub.collect_stdin', return_value=b'{data: true}\n'):
        assert verb.main(args=args) is None
    assert 'std_msgs.msg.Bool(data=True)' in capsys.readouterr().out
