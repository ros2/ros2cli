# Copyright 2017 Open Source Robotics Foundation, Inc.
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

import ast
from collections.abc import Iterable
import os
import xml.etree.ElementTree as ET

from catkin_pkg.package import Export
from catkin_pkg.package import Package
from catkin_pkg.package import Person
from ros2pkg.api import get_package_names
from ros2pkg.api import get_prefix_path
from ros2pkg.api.create import create_package_environment
from ros2pkg.api.create import populate_ament_cargo
from ros2pkg.api.create import populate_ament_python


def test_api():
    package_names = get_package_names()
    assert isinstance(package_names, Iterable)

    # explicit dependencies of this package will for sure be available
    assert 'ros2cli' in package_names

    prefix_path = get_prefix_path('ros2cli')
    assert os.path.isdir(prefix_path)

    prefix_path = get_prefix_path('not_existing_package_name')
    assert prefix_path is None

    prefix_path = get_prefix_path('invalid.package.name')
    assert prefix_path is None


def _package_without_description_and_email(name, build_type):
    return Package(
        package_format=3,
        name=name,
        version='0.0.0',
        description=None,
        maintainers=[Person('Nobody', email=None)],
        licenses=['Apache-2.0'],
        exports=[Export('build_type', content=build_type)])


def test_create_package_without_description_and_email(tmp_path):
    package = _package_without_description_and_email('a_python_package', 'ament_python')
    package_directory, source_directory, _ = create_package_environment(package, str(tmp_path))
    populate_ament_python(package, package_directory, source_directory, None)
    root = ET.parse(os.path.join(package_directory, 'package.xml')).getroot()
    assert root.find('description').text is None
    assert root.find('maintainer').attrib['email'] == ''
    with open(os.path.join(package_directory, 'setup.py'), 'r') as h:
        setup_py = ast.parse(h.read())
    setup_calls = [
        node for node in ast.walk(setup_py)
        if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'setup'
    ]
    assert len(setup_calls) == 1
    setup_arguments = {keyword.arg: keyword.value for keyword in setup_calls[0].keywords}
    assert ast.literal_eval(setup_arguments['description']) == ''
    assert ast.literal_eval(setup_arguments['maintainer_email']) == ''

    package = _package_without_description_and_email('a_cargo_package', 'ament_cargo')
    package_directory, _, _ = create_package_environment(package, str(tmp_path))
    populate_ament_cargo(package, package_directory, None)
    with open(os.path.join(package_directory, 'Cargo.toml'), 'r') as h:
        assert 'authors = ["Nobody <>"]\n' in h.read()
