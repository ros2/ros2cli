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
import os
import subprocess
import sys
from unittest.mock import patch

from ros2cli.cli import main


class _BrokenPipeExtension:

    def add_arguments(self, parser, cli_name):
        pass

    def main(self, *, parser, args):
        raise BrokenPipeError('Broken pipe')


def test_broken_pipe_in_extension():
    """Verify BrokenPipeError from an extension returns exit code 1."""
    rc = main(argv=[], extension=_BrokenPipeExtension())
    assert rc == 1


def test_broken_pipe_no_command_help():
    """Verify BrokenPipeError while printing top-level help returns exit code 1."""
    with patch('ros2cli.cli.add_subparsers_on_demand'):
        with patch.object(
            argparse.ArgumentParser,
            'print_help',
            side_effect=BrokenPipeError('Broken pipe'),
        ):
            rc = main(argv=[])
    assert rc == 1


def test_broken_pipe_subprocess_quiet_exit():
    """Verify piped CLI exit produces no BrokenPipeError or flush warning on stderr."""
    script = (
        'import sys\n'
        'from ros2cli.cli import main\n'
        'class _SpamExt:\n'
        '    def add_arguments(self, parser, cli_name): pass\n'
        '    def main(self, *, parser, args):\n'
        '        for i in range(100000):\n'
        '            print(f"line {i} " + "x" * 100)\n'
        '        return 0\n'
        'sys.exit(main(argv=[], extension=_SpamExt()))\n'
    )
    env = os.environ.copy()
    env['PYTHONPATH'] = os.pathsep.join(sys.path)
    proc = subprocess.Popen(
        [sys.executable, '-c', script],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        env=env,
    )
    first_line = proc.stdout.readline()
    assert first_line.startswith(b'line 0 ')
    proc.stdout.close()
    stderr = proc.stderr.read()
    rc = proc.wait(timeout=10)
    assert stderr == b''
    assert rc == 1
