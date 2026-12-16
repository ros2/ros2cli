# Copyright 2018 Open Source Robotics Foundation, Inc.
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

import time

from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.srv import GetAvailableTransitions
from lifecycle_msgs.srv import GetState

import rclpy

from ros2node.api import get_node_names as get_all_node_names

from ros2service.api import get_service_names_and_types


def get_node_names(*, node, include_hidden_nodes=False):
    node_names = get_all_node_names(
        node=node, include_hidden_nodes=include_hidden_nodes)
    service_names_and_types = get_service_names_and_types(
        node=node, include_hidden_services=include_hidden_nodes)
    return [
        n for n in node_names
        if _has_lifecycle(n.full_name, service_names_and_types)]


def _has_lifecycle(node_name, service_names_and_types):
    for (service_name, service_types) in service_names_and_types:
        if (
            service_name == f'{node_name}/get_state' and
            'lifecycle_msgs/srv/GetState' in service_types
        ):
            return True
    return False


def _call_services(node, service_type, service_suffix, requests, timeout=None):
    """
    Call a service of several nodes and wait for the responses.

    :param node: the node used to call the services
    :param service_type: the type of the services
    :param service_suffix: the name of the service, relative to each node
    :param requests: a dict of requests, per node name
    :param timeout: maximum time to wait, in seconds, for the services to be
      available and to respond (default: waits indefinitely)
    :return: a dict of responses or exceptions, per node name
    """
    deadline = None if timeout is None else time.monotonic() + timeout

    def remaining():
        return None if deadline is None else max(deadline - time.monotonic(), 0.0)

    clients = {
        node_name: node.create_client(service_type, f'{node_name}/{service_suffix}')
        for node_name in requests}
    try:
        futures = {}
        # call each service as soon as it is ready
        while True:
            for node_name in [n for n in requests if n not in futures]:
                if clients[node_name].service_is_ready():
                    futures[node_name] = clients[node_name].call_async(requests[node_name])
            if len(futures) == len(clients):
                break
            if deadline is not None and remaining() == 0.0:
                raise RuntimeError(
                    f'Timed out waiting for {service_suffix} service (timeout: {timeout}s)')
            spin_timeout = 1.0 if deadline is None else min(1.0, remaining())
            rclpy.spin_once(node, timeout_sec=spin_timeout)

        # wait for all responses
        for future in futures.values():
            rclpy.spin_until_future_complete(node, future, timeout_sec=remaining())
            if not future.done():
                raise RuntimeError(
                    f'Timed out waiting for {service_suffix} response (timeout: {timeout}s)')

        # return the response or the exception for each node
        return {
            node_name: future.result() if future.result() is not None else future.exception()
            for node_name, future in futures.items()}
    finally:
        for client in clients.values():
            node.destroy_client(client)


def call_get_states(*, node, node_names, timeout=None):
    responses = _call_services(
        node, GetState, 'get_state',
        {node_name: GetState.Request() for node_name in node_names}, timeout)
    # return current state or exception for each node
    return {
        node_name: response if isinstance(response, Exception) else response.current_state
        for node_name, response in responses.items()}


def call_get_available_transitions(*, node, states, timeout=None):
    return _call_get_transitions(node, states, 'get_available_transitions', timeout)


def call_get_transition_graph(*, node, states, timeout=None):
    return _call_get_transitions(node, states, 'get_transition_graph', timeout)


def _call_get_transitions(node, states, service_name, timeout=None):
    responses = _call_services(
        node, GetAvailableTransitions, service_name,
        {node_name: GetAvailableTransitions.Request() for node_name in states}, timeout)
    # return transitions from current state or exception for each node
    transitions = {}
    for node_name, response in responses.items():
        if isinstance(response, Exception):
            transitions[node_name] = response
            continue
        transitions[node_name] = [
            transition_description
            for transition_description in response.available_transitions
            if (
                states[node_name] is None or
                transition_description.start_state == states[node_name]
            )]
    return transitions


def call_change_states(*, node, transitions, timeout=None):
    requests = {}
    for node_name, transition in transitions.items():
        request = ChangeState.Request()
        request.transition = transition
        requests[node_name] = request
    responses = _call_services(node, ChangeState, 'change_state', requests, timeout)
    # return success flag or exception for each node
    return {
        node_name: response if isinstance(response, Exception) else response.success
        for node_name, response in responses.items()}
