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

from unittest.mock import MagicMock
from unittest.mock import patch
import warnings

from ros2doctor.api.topic import TopicCheck


def test_topic_check_ignores_hidden_topics():
    node = MagicMock()
    node.count_publishers.return_value = 1
    node.count_subscribers.return_value = 0
    node_strategy = MagicMock()
    node_strategy.return_value.__enter__.return_value = node
    topics = ['/fibonacci/_action/feedback', '/fibonacci/_action/status', '/chatter']
    with patch('ros2doctor.api.topic.get_topic_names', return_value=topics), \
            patch('ros2doctor.api.topic.NodeStrategy', node_strategy), \
            warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always')
        result = TopicCheck().check()
    assert result.warning == 1
    assert [str(w.message) for w in caught] == [
        'Publisher without subscriber detected on /chatter.']
