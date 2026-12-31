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

import errno
import functools
import os
import platform
import socket
import sys

import rclpy

import ros2cli.daemon as daemon
from ros2cli.daemon.daemonize import daemonize

from ros2cli.helpers import get_discovery_environment
from ros2cli.helpers import get_ros_domain_id
from ros2cli.helpers import wait_for

from ros2cli.xmlrpc.client import Fault
from ros2cli.xmlrpc.client import ServerProxy


class DaemonNode:

    def __init__(self, args):
        self._args = args
        self._proxy = ServerProxy(
            daemon.get_xmlrpc_server_url(),
            allow_none=True)
        self._methods = []

    @property
    def connected(self):
        try:
            self._methods = [
                method
                for method in self._proxy.system.listMethods()
                if not method.startswith('system.')
            ]
        except (ConnectionRefusedError, ConnectionResetError, TimeoutError):
            return False
        return True

    @property
    def methods(self):
        return self._methods

    @property
    def rmw_implementation(self):
        """Return the RMW implementation of the daemon, or None if unknown."""
        try:
            return self._proxy.system.rmw_implementation()
        except Fault:
            # daemon started by an older version of ros2cli
            return None

    @property
    def discovery_environment(self):
        """Return digests of the discovery variables of the daemon, or None if unknown."""
        try:
            return self._proxy.system.discovery_environment()
        except Fault:
            # daemon started by an older version of ros2cli
            return None

    def __enter__(self):
        self._proxy.__enter__()
        return self

    def __getattr__(self, name):
        return getattr(self._proxy, name)

    def __exit__(self, exc_type, exc_value, traceback):
        self._proxy.__exit__(exc_type, exc_value, traceback)


_shown_warnings = set()


def check_daemon_environment(daemon_node):
    """
    Check that the daemon was started with the current RMW and discovery settings.

    If it was not, print a warning, once per process.

    :param daemon_node: a connected `DaemonNode`.
    :return: `True` if the daemon can be used, `False` otherwise.
    """
    try:
        daemon_rmw = daemon_node.rmw_implementation
        daemon_environment = daemon_node.discovery_environment
    except (ConnectionError, TimeoutError):
        # The daemon stopped since the connection was checked
        return False

    rmw = rclpy.get_rmw_implementation_identifier()
    if daemon_rmw is not None and daemon_rmw != rmw:
        warning = (
            f'Warning: the ros2 daemon uses {daemon_rmw}, not {rmw}, so it is not used. '
            'Run `ros2 daemon stop` to restart it with the current RMW implementation.')
    elif daemon_environment is not None:
        # Skip variables that only one of the two versions of ros2cli knows
        changed = [
            name for name, value in sorted(get_discovery_environment().items())
            if daemon_environment.get(name, value) != value]
        if not changed:
            return True
        warning = (
            f"Warning: {', '.join(changed)} changed since the ros2 daemon started, "
            'so it is not used. '
            'Run `ros2 daemon stop` to restart it with the current environment.')
    else:
        return True

    if warning not in _shown_warnings:
        _shown_warnings.add(warning)
        print(warning, file=sys.stderr)
    return False


def is_daemon_running(args):
    """
    Check if the daemon node is running.

    :param args: `DaemonNode` arguments namespace.
    """
    with DaemonNode(args) as node:
        return node.connected


def _is_daemon_address_free():
    # Mirror LocalXMLRPCServer.allow_reuse_address: SO_REUSEADDR on
    # non-Windows so TIME_WAIT doesn't make us falsely report busy.
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            if os.name != 'nt':
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(daemon.get_address())
        return True
    except socket.error as e:
        if e.errno == errno.EADDRINUSE:
            return False
        raise


def shutdown_daemon(args, timeout=None):
    """
    Shut down daemon node if it's running.

    :param args: `DaemonNode` arguments namespace.
    :param timeout: optional duration, in seconds, to wait
      until the daemon node is fully shut down. Non-positive
      durations will result in an indefinite wait.
    :return: `True` if the daemon was shut down,
      `False` if it was already shut down.
    :raises: if it fails to shutdown the daemon.
    """
    with DaemonNode(args) as node:
        if not node.connected:
            return False
        node.system.shutdown()
        if timeout is not None:
            # Both conditions matter: a caller spawning a new daemon
            # right after this returns needs the address to be free.
            predicate = (
                lambda: not node.connected and _is_daemon_address_free()
            )
            if not wait_for(predicate, timeout):
                raise RuntimeError(
                    'Timed out waiting for '
                    'daemon to shutdown'
                )
        return True


def spawn_daemon(args, timeout=None, debug=False, inactivity_timeout=2 * 60 * 60):
    """
    Spawn daemon node if it's not running.

    To avoid TOCTOU races, this function instantiates
    the XMLRPC server (binding the socket in the process)
    and transfers it to the daemon process through pipes
    (sending the inheritable socket with it). In a sense,
    the socket functionally behaves as a mutex.

    :param args: `DaemonNode` arguments namespace.
    :param timeout: optional duration, in seconds, to wait
      until the daemon node is ready. Non-positive
      durations will result in an indefinite wait.
    :param debug: if `True`, the daemon process will output
      to the current `stdout` and `stderr` streams.
    :param inactivity_timeout: duration, in seconds, of inactivity
      after which the spawned daemon shuts down. A negative value
      disables the timeout, so the daemon runs until explicitly
      stopped.
    :return: `True` if the daemon was spawned,
      `False` if it was already running.
    :raises: if it fails to spawn the daemon.
    """
    # Acquire socket by instantiating XMLRPC server.
    try:
        server = daemon.make_xmlrpc_server()
        server.socket.set_inheritable(True)
    except socket.error as e:
        if e.errno == errno.EADDRINUSE:
            # Failed to acquire socket
            # Daemon already running
            return False
        raise

    # During tab completion on the ros2 tooling, we can get here and attempt to spawn a daemon.
    # In that scenario, there may be open file descriptors that can prevent us from successfully
    # daemonizing, and instead cause the terminal to hang.  Here we mark all file handles except
    # for 0, 1, 2, and the server socket as non-inheritable, which will cause daemonize() to close
    # those file descriptors.  See https://github.com/ros2/ros2cli/issues/851 for more details.
    if platform.system() != 'Windows':
        # Some unices have a high soft_limit; read fdsize if available.
        fdlimit = None
        try:
            string_to_find = 'FDSize:'
            with open('/proc/self/status', 'r') as f:
                for line in f:
                    if line.startswith(string_to_find):
                        fdlimit = int(line[len(string_to_find):].strip())
                        break
        except (FileNotFoundError, ValueError):
            pass
        # The soft limit might be quite high on some systems.
        if fdlimit is None:
            import resource
            fdlimit, _ = resource.getrlimit(resource.RLIMIT_NOFILE)
        for i in range(3, fdlimit):
            try:
                if i != server.socket.fileno() and os.get_inheritable(i):
                    os.set_inheritable(i, False)
            except OSError:
                # Just in case the file handles might be [3(closed), ..., 8(pipe handle), ...]
                continue

    # Transfer XMLRPC server to daemon (and the socket with it).
    try:
        tags = {
            'name': 'ros2-daemon', 'ros_domain_id': get_ros_domain_id(),
            'rmw_implementation': rclpy.get_rmw_implementation_identifier()}

        daemonize(
            functools.partial(
                daemon.serve_and_close, server, timeout=inactivity_timeout),
            tags=tags, timeout=timeout, debug=debug)
    finally:
        server.server_close()

    return True


def add_arguments(parser):
    pass
