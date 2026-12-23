# Copyright 2020 Open Source Robotics Foundation, Inc.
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
import time

import pytest

import rclpy
import rclpy.action
from rclpy.endpoint_info import EndpointTypeEnum

from rclpy.utilities import get_rmw_implementation_identifier

from ros2cli.node.daemon import DaemonNode
from ros2cli.node.daemon import is_daemon_running
from ros2cli.node.daemon import shutdown_daemon
from ros2cli.node.daemon import spawn_daemon
from ros2cli.verb.daemon.start import StartVerb

try:
    from rmw_test_fixture_implementation import rmw_test_isolation_start
    from rmw_test_fixture_implementation import rmw_test_isolation_stop
    _HAS_RMW_ISOLATION = True
except ImportError:
    _HAS_RMW_ISOLATION = False

import test_msgs.action
import test_msgs.msg
import test_msgs.srv


TEST_NODE_NAME = 'test_node'
TEST_NODE_NAMESPACE = '/test'
TEST_NODE_ENCLAVE = '/'
TEST_TOPIC_NAME = '/test/topic'
TEST_TOPIC_TYPE = 'test_msgs/msg/Empty'
TEST_TOPIC_PUBLISHER_QOS = rclpy.qos.QoSProfile(
    reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
    durability=rclpy.qos.DurabilityPolicy.VOLATILE,
    history=rclpy.qos.HistoryPolicy.KEEP_ALL
)
TEST_TOPIC_SUBSCRIPTION_QOS = rclpy.qos.QoSProfile(
    reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
    durability=rclpy.qos.DurabilityPolicy.VOLATILE,
    history=rclpy.qos.HistoryPolicy.KEEP_LAST,
    depth=8
)
TEST_SERVICE_CLIENT_QOS = TEST_TOPIC_PUBLISHER_QOS
TEST_SERVICE_SERVER_QOS = TEST_TOPIC_SUBSCRIPTION_QOS
TEST_SERVICE_NAME = '/test/service'
TEST_SERVICE_TYPE = 'test_msgs/srv/Empty'
TEST_ACTION_NAME = '/test/action'
TEST_ACTION_TYPE = 'test_msgs/action/Fibonacci'


@pytest.fixture(autouse=True, scope='session')
def rmw_isolation():
    """Start RMW isolation before spawning the daemon."""
    if _HAS_RMW_ISOLATION:
        rmw_test_isolation_start()
    yield
    if _HAS_RMW_ISOLATION:
        rmw_test_isolation_stop()


@pytest.fixture(autouse=True, scope='module')
def local_node():
    with rclpy.init():
        node = rclpy.create_node(
            node_name=TEST_NODE_NAME, namespace=TEST_NODE_NAMESPACE
        )
        publisher = node.create_publisher(
            msg_type=test_msgs.msg.Empty,
            topic=TEST_TOPIC_NAME,
            qos_profile=TEST_TOPIC_PUBLISHER_QOS
        )
        publisher  # to avoid "assigned by never used" warning
        subscription = node.create_subscription(
            msg_type=test_msgs.msg.Empty,
            topic=TEST_TOPIC_NAME,
            callback=(lambda msg: None),
            qos_profile=TEST_TOPIC_SUBSCRIPTION_QOS
        )
        subscription  # to avoid "assigned by never used" warning
        service = node.create_service(
            srv_type=test_msgs.srv.Empty,
            srv_name=TEST_SERVICE_NAME,
            callback=(lambda req, res: res),
            qos_profile=TEST_SERVICE_SERVER_QOS
        )
        service  # to avoid "assigned by never used" warning
        client = node.create_client(
            srv_type=test_msgs.srv.Empty,
            srv_name=TEST_SERVICE_NAME,
            qos_profile=TEST_SERVICE_CLIENT_QOS
        )
        client  # to avoid "assigned by never used" warning

        def noop_execute_callback(goal_handle):
            goal_handle.succeed()
            return test_msgs.action.Fibonacci.Result()

        action_server = rclpy.action.ActionServer(
            node=node,
            action_type=test_msgs.action.Fibonacci,
            action_name=TEST_ACTION_NAME,
            execute_callback=noop_execute_callback
        )
        action_server  # to avoid "assigned by never used" warning
        action_client = rclpy.action.ActionClient(
            node=node,
            action_type=test_msgs.action.Fibonacci,
            action_name=TEST_ACTION_NAME
        )
        action_client  # to avoid "assigned by never used" warning

        yield node


@pytest.fixture(scope='module')
def daemon_node():
    if is_daemon_running(args=[]):
        assert shutdown_daemon(args=[], timeout=5.0)
    assert spawn_daemon(args=[], timeout=5.0)
    with DaemonNode(args=[]) as node:
        if not node.connected:
            pytest.fail(
                f'failed to connect daemon {TEST_NODE_NAMESPACE}/{TEST_NODE_NAME}'
            )
        attempts = 3
        delay_between_attempts = 2  # seconds
        for _ in range(attempts):
            node_names_and_namespaces = node.get_node_names_and_namespaces()
            if [TEST_NODE_NAME, TEST_NODE_NAMESPACE] in node_names_and_namespaces:
                break
            time.sleep(delay_between_attempts)
        else:
            pytest.fail(
                f'daemon failed to discover {TEST_NODE_NAMESPACE}/{TEST_NODE_NAME}'
            )
        yield node
    # Wait for full teardown so the next module's fixture can rebind.
    shutdown_daemon(args=[], timeout=5.0)


def test_rmw_implementation(daemon_node):
    assert daemon_node.rmw_implementation == get_rmw_implementation_identifier()


def test_get_name(daemon_node):
    assert 'daemon' in daemon_node.get_name()


def test_get_namespace(daemon_node):
    assert '/' == daemon_node.get_namespace()


def test_get_node_names_and_namespaces(daemon_node):
    node_names_and_namespaces = daemon_node.get_node_names_and_namespaces()
    assert [TEST_NODE_NAME, TEST_NODE_NAMESPACE] in node_names_and_namespaces


def test_get_node_names_and_namespaces_with_enclaves(daemon_node):
    node_names_and_namespaces = daemon_node.get_node_names_and_namespaces_with_enclaves()
    assert [TEST_NODE_NAME, TEST_NODE_NAMESPACE, TEST_NODE_ENCLAVE] in node_names_and_namespaces


def test_get_topic_names_and_types(daemon_node):
    topic_names_and_types = daemon_node.get_topic_names_and_types()
    assert [TEST_TOPIC_NAME, [TEST_TOPIC_TYPE]] in topic_names_and_types


def test_get_service_names_and_types(daemon_node):
    service_names_and_types = daemon_node.get_service_names_and_types()
    assert [TEST_SERVICE_NAME, [TEST_SERVICE_TYPE]] in service_names_and_types


def test_get_action_names_and_types(daemon_node):
    action_names_and_types = daemon_node.get_action_names_and_types()
    assert [TEST_ACTION_NAME, [TEST_ACTION_TYPE]] in action_names_and_types


def test_get_publisher_names_and_types_by_node(daemon_node):
    topic_names_and_types = daemon_node.get_publisher_names_and_types_by_node(
        TEST_NODE_NAME, TEST_NODE_NAMESPACE
    )
    assert [TEST_TOPIC_NAME, [TEST_TOPIC_TYPE]] in topic_names_and_types


def test_daemon_does_not_publish_on_rosout(daemon_node):
    topic_names_and_types = daemon_node.get_publisher_names_and_types_by_node(
        daemon_node.get_name(), daemon_node.get_namespace()
    )
    assert '/rosout' not in [name for name, _ in topic_names_and_types]


def test_get_subscriber_names_and_types_by_node(daemon_node):
    topic_names_and_types = daemon_node.get_subscriber_names_and_types_by_node(
        TEST_NODE_NAME, TEST_NODE_NAMESPACE
    )
    assert [TEST_TOPIC_NAME, [TEST_TOPIC_TYPE]] in topic_names_and_types


def test_get_service_names_and_types_by_node(daemon_node):
    service_names_and_types = daemon_node.get_service_names_and_types_by_node(
        TEST_NODE_NAME, TEST_NODE_NAMESPACE
    )
    assert [TEST_SERVICE_NAME, [TEST_SERVICE_TYPE]] in service_names_and_types


def test_get_client_names_and_types_by_node(daemon_node):
    service_names_and_types = daemon_node.get_client_names_and_types_by_node(
        TEST_NODE_NAME, TEST_NODE_NAMESPACE
    )
    assert [TEST_SERVICE_NAME, [TEST_SERVICE_TYPE]] in service_names_and_types


def test_get_action_server_names_and_types_by_node(daemon_node):
    action_names_and_types = daemon_node.get_action_server_names_and_types_by_node(
        TEST_NODE_NAME, TEST_NODE_NAMESPACE
    )
    assert [TEST_ACTION_NAME, [TEST_ACTION_TYPE]] in action_names_and_types


def test_get_action_client_names_and_types_by_node(daemon_node):
    action_names_and_types = daemon_node.get_action_client_names_and_types_by_node(
        TEST_NODE_NAME, TEST_NODE_NAMESPACE
    )
    assert [TEST_ACTION_NAME, [TEST_ACTION_TYPE]] in action_names_and_types


def test_get_publishers_info_by_topic(daemon_node):
    publishers_info = daemon_node.get_publishers_info_by_topic(TEST_TOPIC_NAME)
    assert len(publishers_info) == 1
    test_publisher_info = publishers_info[0]
    assert test_publisher_info.node_name == TEST_NODE_NAME
    assert test_publisher_info.node_namespace == TEST_NODE_NAMESPACE
    assert test_publisher_info.topic_type == TEST_TOPIC_TYPE
    assert test_publisher_info.qos_profile.durability == \
        TEST_TOPIC_PUBLISHER_QOS.durability
    assert test_publisher_info.qos_profile.reliability == \
        TEST_TOPIC_PUBLISHER_QOS.reliability
    if get_rmw_implementation_identifier() != 'rmw_connextdds':
        # rmw_connextdds does not collect the QoS history from discovery.
        # See more details for https://github.com/ros2/ros2cli/issues/1054
        assert test_publisher_info.qos_profile.history == \
            TEST_TOPIC_PUBLISHER_QOS.history


def test_get_subscriptions_info_by_topic(daemon_node):
    subscriptions_info = daemon_node.get_subscriptions_info_by_topic(TEST_TOPIC_NAME)
    assert len(subscriptions_info) == 1
    test_subscription_info = subscriptions_info[0]
    assert test_subscription_info.node_name == TEST_NODE_NAME
    assert test_subscription_info.node_namespace == TEST_NODE_NAMESPACE
    assert test_subscription_info.topic_type == TEST_TOPIC_TYPE
    assert test_subscription_info.qos_profile.durability == \
        TEST_TOPIC_SUBSCRIPTION_QOS.durability
    assert test_subscription_info.qos_profile.reliability == \
        TEST_TOPIC_SUBSCRIPTION_QOS.reliability
    if get_rmw_implementation_identifier() != 'rmw_connextdds':
        # rmw_connextdds does not collect the QoS history and depth from discovery
        # See more details for https://github.com/ros2/ros2cli/issues/1054
        assert test_subscription_info.qos_profile.history == \
            TEST_TOPIC_SUBSCRIPTION_QOS.history
        assert test_subscription_info.qos_profile.depth == \
            TEST_TOPIC_SUBSCRIPTION_QOS.depth


def test_get_clients_info_by_service(daemon_node):
    clients_info = daemon_node.get_clients_info_by_service(TEST_SERVICE_NAME)
    assert len(clients_info) == 1
    test_client_info = clients_info[0]
    assert test_client_info.node_name == TEST_NODE_NAME
    assert test_client_info.node_namespace == TEST_NODE_NAMESPACE
    assert test_client_info.service_type == TEST_SERVICE_TYPE
    assert test_client_info.endpoint_type == EndpointTypeEnum.CLIENT
    assert (test_client_info.endpoint_count == 1 or test_client_info.endpoint_count == 2)
    assert len(test_client_info.qos_profiles) == test_client_info.endpoint_count
    assert len(test_client_info.endpoint_gids) == test_client_info.endpoint_count
    for i in range(test_client_info.endpoint_count):
        assert test_client_info.qos_profiles[i].durability == \
            TEST_SERVICE_CLIENT_QOS.durability
        assert test_client_info.qos_profiles[i].reliability == \
            TEST_SERVICE_CLIENT_QOS.reliability


def test_get_servers_info_by_service(daemon_node):
    servers_info = daemon_node.get_servers_info_by_service(TEST_SERVICE_NAME)
    assert len(servers_info) == 1
    test_server_info = servers_info[0]
    assert test_server_info.node_name == TEST_NODE_NAME
    assert test_server_info.node_namespace == TEST_NODE_NAMESPACE
    assert test_server_info.service_type == TEST_SERVICE_TYPE
    assert test_server_info.endpoint_type == EndpointTypeEnum.SERVER
    assert (test_server_info.endpoint_count == 1 or test_server_info.endpoint_count == 2)
    assert len(test_server_info.qos_profiles) == test_server_info.endpoint_count
    assert len(test_server_info.endpoint_gids) == test_server_info.endpoint_count
    for i in range(test_server_info.endpoint_count):
        assert test_server_info.qos_profiles[i].durability == \
            TEST_SERVICE_SERVER_QOS.durability
        assert test_server_info.qos_profiles[i].reliability == \
            TEST_SERVICE_SERVER_QOS.reliability


def test_get_action_clients_info_by_action(daemon_node):
    clients_info = daemon_node.get_action_clients_info_by_action(TEST_ACTION_NAME)
    assert len(clients_info) == 1
    test_client_info = clients_info[0]
    assert test_client_info.node_name == TEST_NODE_NAME
    assert test_client_info.node_namespace == TEST_NODE_NAMESPACE
    assert test_client_info.action_type == TEST_ACTION_TYPE
    assert test_client_info.endpoint_type == EndpointTypeEnum.CLIENT
    goal_info = test_client_info.goal_service_info
    assert goal_info.service_type == TEST_ACTION_TYPE + '_SendGoal'
    assert goal_info.endpoint_type == EndpointTypeEnum.CLIENT
    assert (goal_info.endpoint_count == 1 or goal_info.endpoint_count == 2)
    assert len(goal_info.qos_profiles) == goal_info.endpoint_count
    assert len(goal_info.endpoint_gids) == goal_info.endpoint_count
    assert test_client_info.cancel_service_info.service_type == 'action_msgs/srv/CancelGoal'
    assert test_client_info.result_service_info.service_type == TEST_ACTION_TYPE + '_GetResult'
    feedback_info = test_client_info.feedback_topic_info
    assert feedback_info.topic_type == TEST_ACTION_TYPE + '_FeedbackMessage'
    assert feedback_info.endpoint_type == EndpointTypeEnum.SUBSCRIPTION
    status_info = test_client_info.status_topic_info
    assert status_info.topic_type == 'action_msgs/msg/GoalStatusArray'
    assert status_info.endpoint_type == EndpointTypeEnum.SUBSCRIPTION


def test_get_action_servers_info_by_action(daemon_node):
    servers_info = daemon_node.get_action_servers_info_by_action(TEST_ACTION_NAME)
    assert len(servers_info) == 1
    test_server_info = servers_info[0]
    assert test_server_info.node_name == TEST_NODE_NAME
    assert test_server_info.node_namespace == TEST_NODE_NAMESPACE
    assert test_server_info.action_type == TEST_ACTION_TYPE
    assert test_server_info.endpoint_type == EndpointTypeEnum.SERVER
    goal_info = test_server_info.goal_service_info
    assert goal_info.service_type == TEST_ACTION_TYPE + '_SendGoal'
    assert goal_info.endpoint_type == EndpointTypeEnum.SERVER
    assert (goal_info.endpoint_count == 1 or goal_info.endpoint_count == 2)
    assert len(goal_info.qos_profiles) == goal_info.endpoint_count
    assert len(goal_info.endpoint_gids) == goal_info.endpoint_count
    assert test_server_info.cancel_service_info.service_type == 'action_msgs/srv/CancelGoal'
    assert test_server_info.result_service_info.service_type == TEST_ACTION_TYPE + '_GetResult'
    feedback_info = test_server_info.feedback_topic_info
    assert feedback_info.topic_type == TEST_ACTION_TYPE + '_FeedbackMessage'
    assert feedback_info.endpoint_type == EndpointTypeEnum.PUBLISHER
    status_info = test_server_info.status_topic_info
    assert status_info.topic_type == 'action_msgs/msg/GoalStatusArray'
    assert status_info.endpoint_type == EndpointTypeEnum.PUBLISHER


def test_count_publishers(daemon_node):
    assert 1 == daemon_node.count_publishers(TEST_TOPIC_NAME)


def test_count_subscribers(daemon_node):
    assert 1 == daemon_node.count_subscribers(TEST_TOPIC_NAME)


def test_count_clients(daemon_node):
    assert 1 == daemon_node.count_clients(TEST_SERVICE_NAME)


def test_count_services(daemon_node):
    assert 1 == daemon_node.count_services(TEST_SERVICE_NAME)


def test_count_action_clients(daemon_node):
    assert 1 == daemon_node.count_action_clients(TEST_ACTION_NAME)


def test_count_action_servers(daemon_node):
    assert 1 == daemon_node.count_action_servers(TEST_ACTION_NAME)


def _wait_until(predicate, timeout):
    # Polling is_daemon_running() uses system.listMethods, which is not a
    # timer-resetting RPC, so it never keeps the daemon alive artificially.
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.2)
    return predicate()


def test_start_verb_exposes_timeout_argument():
    parser = argparse.ArgumentParser()
    StartVerb().add_arguments(parser, 'daemon')
    # Default preserves the long-standing 2 hour inactivity timeout.
    assert parser.parse_args([]).timeout == 2 * 60 * 60
    # A negative value is accepted and means "never time out".
    assert parser.parse_args(['--timeout', '-1']).timeout == -1


@pytest.mark.parametrize('security_enable,warned', [('true', True), ('false', False)])
def test_start_verb_warns_when_security_enabled(
    monkeypatch, capsys, security_enable, warned
):
    monkeypatch.setenv('ROS_SECURITY_ENABLE', security_enable)
    monkeypatch.setattr(
        'ros2cli.verb.daemon.start.spawn_daemon', lambda *args, **kwargs: True)
    parser = argparse.ArgumentParser()
    StartVerb().add_arguments(parser, 'daemon')
    StartVerb().main(args=parser.parse_args([]))
    captured = capsys.readouterr()
    assert captured.out == 'The daemon has been started\n'
    assert ('ROS_SECURITY_ENABLE' in captured.err) is warned


def test_daemon_shuts_down_after_inactivity_timeout():
    if is_daemon_running(args=[]):
        assert shutdown_daemon(args=[], timeout=5.0)
    assert spawn_daemon(args=[], timeout=5.0, inactivity_timeout=5)
    assert _wait_until(lambda: is_daemon_running(args=[]), timeout=10.0), \
        'daemon did not come up'
    assert _wait_until(lambda: not is_daemon_running(args=[]), timeout=60.0), \
        'daemon did not shut down after its inactivity timeout elapsed'


def test_negative_inactivity_timeout_never_shuts_down():
    if is_daemon_running(args=[]):
        assert shutdown_daemon(args=[], timeout=5.0)
    assert spawn_daemon(args=[], timeout=5.0, inactivity_timeout=-1)
    try:
        assert _wait_until(lambda: is_daemon_running(args=[]), timeout=10.0)
        # Stays up well past any short inactivity window.
        time.sleep(8.0)
        assert is_daemon_running(args=[])
    finally:
        assert shutdown_daemon(args=[], timeout=5.0)
