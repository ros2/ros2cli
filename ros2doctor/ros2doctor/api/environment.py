# Copyright 2025 Open Source Robotics Foundation, Inc.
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

import os
from typing import Literal

from rclpy.utilities import get_rmw_implementation_identifier
from ros2cli.helpers import get_ros_domain_id
from ros2doctor.api import DoctorCheck
from ros2doctor.api import DoctorReport
from ros2doctor.api import RCUTILS_ENVIRONMENT_VARIABLES
from ros2doctor.api import Report
from ros2doctor.api import Result
from ros2doctor.api import RMW_ENVIRONMENT_VARIABLES
from ros2doctor.api import ROS_ENVIRONMENT_VARIABLES
from ros2doctor.api.format import doctor_error
from ros2doctor.api.format import doctor_warn


DISCOVERY_RANGES = ('SUBNET', 'LOCALHOST', 'OFF', 'SYSTEM_DEFAULT')

# With a higher domain ID, the ports that DDS uses are over 65535
MAX_DDS_DOMAIN_ID = 232


class EnvironmentCheck(DoctorCheck):
    """Check the environment variables that control discovery."""

    def category(self) -> Literal['environment']:
        return 'environment'

    def check(self) -> Result:
        result = Result()
        # These limits and variables only apply to DDS
        uses_dds = get_rmw_implementation_identifier() != 'rmw_zenoh_cpp'

        try:
            domain_id = get_ros_domain_id()
        except ValueError as e:
            doctor_error(f'{e}.')
            result.add_error()
        else:
            if domain_id < 0 or (uses_dds and domain_id > MAX_DDS_DOMAIN_ID):
                doctor_error(
                    f'ROS_DOMAIN_ID is {domain_id}, but it must be between 0 and '
                    f'{MAX_DDS_DOMAIN_ID}.')
                result.add_error()

        if not uses_dds:
            return result

        discovery_range = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') or 'SUBNET'
        if discovery_range not in DISCOVERY_RANGES:
            doctor_error(
                f"ROS_AUTOMATIC_DISCOVERY_RANGE is '{discovery_range}', which is not valid, "
                'so only nodes on this host are discovered. '
                f"Use one of {', '.join(DISCOVERY_RANGES)}.")
            result.add_error()
        elif discovery_range == 'LOCALHOST':
            doctor_warn(
                'ROS_AUTOMATIC_DISCOVERY_RANGE is LOCALHOST, so nodes on other hosts '
                'are only discovered if they are in ROS_STATIC_PEERS.')
            result.add_warning()
        elif discovery_range == 'OFF':
            doctor_warn(
                'ROS_AUTOMATIC_DISCOVERY_RANGE is OFF, so no other nodes are discovered.')
            result.add_warning()

        if os.environ.get('ROS_STATIC_PEERS') and discovery_range in ('OFF', 'SYSTEM_DEFAULT'):
            doctor_warn(
                'ROS_STATIC_PEERS is ignored because ROS_AUTOMATIC_DISCOVERY_RANGE is '
                f'{discovery_range}.')
            result.add_warning()
        return result


class EnvironmentReport(DoctorReport):
    """Report current ROS and RMW environment variable information."""

    def category(self) -> Literal['environment']:
        return 'environment'

    def report(self) -> Report:
        environment_report = Report('ROS ENVIRONMENT')

        rmw_name = get_rmw_implementation_identifier()

        rmw_environment_variables: list[str] = RMW_ENVIRONMENT_VARIABLES.get(rmw_name, [])

        ros_variable_list: list[str] = []
        rmw_variable_list: list[str] = []
        rcutils_variable_list: list[str] = []

        for key, value in sorted(os.environ.items()):
            if key in ROS_ENVIRONMENT_VARIABLES:
                ros_variable_list.append(f'{key}={value}')
            if key in RCUTILS_ENVIRONMENT_VARIABLES:
                rcutils_variable_list.append(f'{key}={value}')
            if key in rmw_environment_variables:
                rmw_variable_list.append(f'{key}={value}')

        environment_report.add_to_report('ROS environment variables',
                                         ', '.join(ros_variable_list))
        environment_report.add_to_report('rcutils environment variables',
                                         ', '.join(rcutils_variable_list))

        if rmw_environment_variables:
            environment_report.add_to_report(
                'rmw environment variables',
                ', '.join(rmw_variable_list))
        return environment_report
