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

from ros2cli.command.extension_points import ExtensionPointsCommand
from ros2cli.command.extensions import ExtensionsCommand


def test_extension_points_verbose(capsys):
    args = argparse.Namespace(all=True, verbose=True)
    ExtensionPointsCommand().main(parser=None, args=args)
    out = capsys.readouterr().out
    assert 'ros2cli.command: ' in out
    assert 'module_name: ros2cli.command' in out
    assert 'attributes: CommandExtension' in out


def test_extensions_verbose(capsys):
    args = argparse.Namespace(all=True, verbose=True)
    ExtensionsCommand().main(parser=None, args=args)
    out = capsys.readouterr().out
    assert 'daemon: Various daemon related sub-commands' in out
    assert 'module_name: ros2cli.command.daemon' in out
    assert 'attributes: DaemonCommand' in out
    assert 'distribution: ros2cli ' in out
