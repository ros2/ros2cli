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

from rclpy.node import HIDDEN_NODE_PREFIX
from ros2cli.helpers import is_security_enabled
from ros2cli.node.daemon import DaemonNode
from ros2cli.node.direct import DirectNode
from ros2doctor.api import DoctorCheck
from ros2doctor.api import Result
from ros2doctor.api.format import doctor_warn


# Seconds to wait for nodes that the daemon might not know
DISCOVERY_TIME = 2.0


class DaemonCheck(DoctorCheck):
    """Check that the daemon knows all the nodes that can be discovered."""

    def category(self):
        return 'daemon'

    def check(self):
        """Compare the nodes that the daemon knows with the ones discovered directly."""
        result = Result()
        if is_security_enabled():
            # Commands don't use the daemon
            return result
        with DaemonNode(None) as daemon_node:
            if not daemon_node.connected:
                return result
            with DirectNode(argparse.Namespace(spin_time=DISCOVERY_TIME)) as direct_node:
                discovered = self._get_node_names(direct_node)
            missing = discovered - self._get_node_names(daemon_node)
        if missing:
            doctor_warn(
                f"The ros2 daemon does not know these nodes: {', '.join(sorted(missing))}. "
                'Run `ros2 daemon stop` to restart it with the current environment.')
            result.add_warning()
        return result

    @staticmethod
    def _get_node_names(node):
        return {
            f"{namespace.rstrip('/')}/{name}"
            for name, namespace in node.get_node_names_and_namespaces()
            if not name.startswith(HIDDEN_NODE_PREFIX)}
