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

from rclpy.qos import QoSLivelinessPolicy
from rclpy.qos import QoSProfile

from ros2service.verb import call
from ros2service.verb.call import CallVerb
from ros2service.verb.call import requester


def test_invalid_yaml_values():
    result = requester(
        'test_msgs/srv/BasicTypes', '/basic', 'a: [', None,
        QoSProfile(depth=10))
    assert result.startswith('The passed value needs to be in YAML format')


def test_qos_liveliness_is_used(monkeypatch):
    used_profiles = []

    def fake_requester(service_type, service_name, values, period, qos_profile, timeout):
        used_profiles.append(qos_profile)

    monkeypatch.setattr(call, 'requester', fake_requester)
    args = argparse.Namespace(
        rate=None, qos_profile='services_default', qos_reliability=None,
        qos_durability=None, qos_depth=None, qos_history=None,
        qos_liveliness='manual_by_topic', qos_liveliness_lease_duration_seconds=2,
        stdin=False, values='{}', service_type='test_msgs/srv/Empty',
        service_name='/empty', timeout=None)
    CallVerb().main(args=args)
    assert used_profiles[0].liveliness == QoSLivelinessPolicy.MANUAL_BY_TOPIC
    assert used_profiles[0].liveliness_lease_duration.nanoseconds == 2 * 10**9
