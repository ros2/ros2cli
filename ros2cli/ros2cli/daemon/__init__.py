# Copyright 2017-2021 Open Source Robotics Foundation, Inc.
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
import uuid

import rclpy

from ros2cli.helpers import before_invocation
from ros2cli.helpers import get_discovery_environment
from ros2cli.helpers import get_ros_domain_id

from ros2cli.node.network_aware import NetworkAwareNode

from ros2cli.xmlrpc.local_server import LocalXMLRPCServer
from ros2cli.xmlrpc.local_server import SimpleXMLRPCRequestHandler


def get_port():
    try:
        ros_domain_id = get_ros_domain_id()
    except ValueError as e:
        # RuntimeError is reported by the ros2 command without a traceback
        raise RuntimeError(str(e)) from None
    return 11511 + ros_domain_id


def get_address():
    return '127.0.0.1', get_port()


class RequestHandler(SimpleXMLRPCRequestHandler):
    rpc_paths = ('/ros2cli/',)


def get_xmlrpc_server_url(address=None):
    if not address:
        address = get_address()
    host, port = address
    path = RequestHandler.rpc_paths[0]
    return f'http://{host}:{port}{path}'


def make_xmlrpc_server() -> LocalXMLRPCServer:
    """Make local XMLRPC server listening over ros2cli daemon's default port."""
    address = get_address()

    return LocalXMLRPCServer(
        address, logRequests=False,
        requestHandler=RequestHandler,
        allow_none=True
    )


def serve(server: LocalXMLRPCServer, *, timeout: float = 2 * 60 * 60):
    """
    Serve the ros2cli daemon API using the given `server`.

    :param server: an XMLRPC server instance
    :param timeout: how long, in seconds, to wait before shutting
      down the server due to inactivity. A negative value disables
      the timeout (it becomes ``float('inf')``), so the server runs
      until explicitly stopped.
    """
    # A negative timeout means "never time out"; mirror the convention
    # used by ros2cli.helpers.wait_for.
    if timeout < 0:
        timeout = float('inf')
    ros_domain_id = get_ros_domain_id()
    node_args = argparse.Namespace(
        node_name_suffix=f'_daemon_{ros_domain_id}_{uuid.uuid4().hex}',
        start_parameter_services=False,
        start_type_description_service=False,
        # The daemon logs each request; keep these messages out of /rosout,
        # where they would show in `ros2 log watch` and rqt_console.
        enable_rosout=False)
    with NetworkAwareNode(node_args) as node:
        daemon_logger = node.get_logger()
        functions = [
            node.get_name,
            node.get_namespace,
            node.get_node_names_and_namespaces,
            node.get_node_names_and_namespaces_with_enclaves,
            node.get_topic_names_and_types,
            node.get_service_names_and_types,
            node.get_action_names_and_types,
            node.get_publisher_names_and_types_by_node,
            node.get_publishers_info_by_topic,
            node.get_subscriber_names_and_types_by_node,
            node.get_subscriptions_info_by_topic,
            node.get_service_names_and_types_by_node,
            node.get_servers_info_by_service,
            node.get_clients_info_by_service,
            node.get_client_names_and_types_by_node,
            node.get_action_server_names_and_types_by_node,
            node.get_action_client_names_and_types_by_node,
            node.get_action_clients_info_by_action,
            node.get_action_servers_info_by_action,
            node.count_publishers,
            node.count_subscribers,
            node.count_clients,
            node.count_services,
            node.count_action_clients,
            node.count_action_servers
        ]

        # Dealing with the timeouts in this server is a bit tricky.  The caller
        # passes in an overall inactivity timeout via the 'timeout' parameter;
        # this server should quit when there is no activity within that timeout.
        # The 'server.timeout' specifies how long 'server.handle_request()'
        # should wait in 'select()' before returning with no work to do.  We set
        # the 'server.timeout' to 200 milliseconds so we will react fairly
        # quickly to external signals and quit.  To deal with the overall
        # timeout, each function that is called resets the timer.  The result
        # of all of this is that we properly react to signals (SIGINT and
        # SIGTERM), we properly timeout when we are idle, and we properly quit
        # when we are told to shutdown.

        last_function_call_time = time.time()

        def reset_timer_and_pretty_print(func, *args, **kwargs):
            nonlocal last_function_call_time
            last_function_call_time = time.time()
            arguments = ', '.join([f'{v!r}' for v in (args, kwargs)])
            daemon_logger.info(f'{func.__name__}({arguments})')

        server.register_introspection_functions()
        for func in functions:
            server.register_function(
                before_invocation(
                    func, reset_timer_and_pretty_print))

        shutdown = False

        def timeout_handler():
            nonlocal shutdown

            if time.time() - last_function_call_time > timeout:
                daemon_logger.info('Shutdown due to timeout')
                shutdown = True
        server.handle_timeout = timeout_handler
        server.timeout = 0.2

        # function to shutdown daemon remotely
        def shutdown_handler():
            nonlocal shutdown
            daemon_logger.info('Remote shutdown requested')
            shutdown = True
        server.register_function(shutdown_handler, 'system.shutdown')

        # let clients check that they use the same RMW implementation
        server.register_function(
            rclpy.get_rmw_implementation_identifier, 'system.rmw_implementation')

        # let clients check that they would discover the same nodes
        server.register_function(
            get_discovery_environment, 'system.discovery_environment')

        daemon_logger.info(
            f'Serving XML-RPC on {get_xmlrpc_server_url(server.server_address)}')
        try:
            while rclpy.ok() and not shutdown:
                server.handle_request()
        except KeyboardInterrupt:
            pass


def serve_and_close(server: LocalXMLRPCServer, *, timeout: float = 2 * 60 * 60):
    try:
        serve(server, timeout=timeout)
    finally:
        server.server_close()


def main(*, argv=None):
    parser = argparse.ArgumentParser(
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument(
        '--rmw-implementation', type=str, required=True,
        help='The RMW implementation name (must match the return value of '
             'rclpy.get_rmw_implementation_identifier())')
    parser.add_argument(
        '--ros-domain-id', metavar='N', type=int, required=True,
        help='The ROS domain id (must match the environment variable '
             'ROS_DOMAIN_ID)')
    parser.add_argument(
        '--timeout', metavar='N', type=int, default=2 * 60 * 60,
        help='Shutdown the daemon after N seconds of inactivity. '
             'A negative value disables the timeout, so the daemon '
             'runs until explicitly stopped.')
    args = parser.parse_args(args=argv)

    # the arguments are only passed for visibility in e.g. the process list
    assert args.rmw_implementation == rclpy.get_rmw_implementation_identifier()
    assert args.ros_domain_id == get_ros_domain_id()

    with make_xmlrpc_server() as server:
        serve(server, timeout=args.timeout)


if __name__ == '__main__':
    main()
