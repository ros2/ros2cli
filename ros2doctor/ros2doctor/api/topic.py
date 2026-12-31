# Copyright 2019 Open Source Robotics Foundation, Inc.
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

from rclpy.topic_or_service_is_hidden import topic_or_service_is_hidden
from ros2cli.node.strategy import NodeStrategy
from ros2doctor.api import DoctorCheck
from ros2doctor.api import DoctorReport
from ros2doctor.api import get_topic_names
from ros2doctor.api import Report
from ros2doctor.api import Result
from ros2doctor.api.format import doctor_error
from ros2doctor.api.format import doctor_warn


SKIP_TOPICS = ['/parameter_events', '/rosout']


class TopicCheck(DoctorCheck):
    """Check for pub without sub or sub without pub."""

    def category(self):
        return 'topic'

    def check(self):
        """Check publisher and subscriber counts."""
        result = Result()
        to_be_checked = get_topic_names(skip_topics=SKIP_TOPICS)
        with NodeStrategy(None) as node:
            for topic in to_be_checked:
                # Hidden topics, such as the ones of actions, are used internally
                if topic_or_service_is_hidden(topic):
                    continue
                pub_count = node.count_publishers(topic)
                sub_count = node.count_subscribers(topic)
                if pub_count > 0 and sub_count == 0:
                    doctor_warn(f'Publisher without subscriber detected on {topic}.')
                    result.add_warning()
                elif sub_count > 0 and pub_count == 0:
                    doctor_warn(f'Subscriber without publisher detected on {topic}.')
                    result.add_warning()
        return result


class TopicTypeCheck(DoctorCheck):
    """Check for topics on which nodes use different message types."""

    def category(self):
        return 'topic'

    def check(self):
        """Check the type and type hash of publishers and subscribers."""
        result = Result()
        with NodeStrategy(None) as node:
            for topic, _ in node.get_topic_names_and_types():
                nodes_by_type = {}
                nodes_by_hash = {}
                for info in [*node.get_publishers_info_by_topic(topic),
                             *node.get_subscriptions_info_by_topic(topic)]:
                    name = f"{info.node_namespace.rstrip('/')}/{info.node_name}"
                    nodes_by_type.setdefault(info.topic_type, set()).add(name)
                    # The version is not positive if the RMW implementation does not know the hash
                    if info.topic_type_hash.version > 0:
                        nodes_by_hash.setdefault(str(info.topic_type_hash), set()).add(name)
                if len(nodes_by_type) > 1:
                    doctor_error(
                        f'Different types found on topic {topic}: '
                        f'{self._format(nodes_by_type)}. '
                        'Only publishers and subscribers with the same type can communicate.')
                    result.add_error()
                elif len(nodes_by_hash) > 1:
                    doctor_error(
                        f'Different versions of {next(iter(nodes_by_type))} found on topic '
                        f'{topic}: {self._format(nodes_by_hash)}. '
                        'Build all the nodes with the same version of the message.')
                    result.add_error()
        return result

    @staticmethod
    def _format(nodes_by_key):
        return '; '.join(
            f"{key} ({', '.join(sorted(nodes))})"
            for key, nodes in sorted(nodes_by_key.items()))


class TopicReport(DoctorReport):
    """Report topic related information."""

    def category(self):
        return 'topic'

    def report(self):
        report = Report('TOPIC LIST')
        to_be_reported = get_topic_names(skip_topics=SKIP_TOPICS)
        if not to_be_reported:
            report.add_to_report('topic', 'none')
            report.add_to_report('publisher count', 0)
            report.add_to_report('subscriber count', 0)
        with NodeStrategy(None) as node:
            for topic in to_be_reported:
                report.add_to_report('topic', topic)
                report.add_to_report('publisher count', node.count_publishers(topic))
                report.add_to_report('subscriber count', node.count_subscribers(topic))
        return report
