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

import io
import os
import select
import subprocess
import sys
from unittest.mock import patch

import pytest

from ros2cli.cli import main


class _BrokenPipeStream(io.StringIO):
    """Stream that raises BrokenPipeError on write and flush."""

    def write(self, s):
        raise BrokenPipeError('Broken pipe')

    def flush(self):
        raise BrokenPipeError('Broken pipe')


class _BrokenPipeExtension:

    def add_arguments(self, parser, cli_name):
        pass

    def main(self, *, parser, args):
        raise BrokenPipeError('Unrelated broken pipe')


class _PrintExtension:

    def add_arguments(self, parser, cli_name):
        pass

    def main(self, *, parser, args):
        print('output')
        return 0


def test_unrelated_broken_pipe_is_reraised():
    """Verify BrokenPipeError unrelated to stdout is re-raised."""
    with patch('sys.stdout', io.StringIO()):
        with pytest.raises(BrokenPipeError, match='Unrelated broken pipe'):
            main(argv=[], extension=_BrokenPipeExtension())


def test_broken_pipe_in_extension_stdout():
    """Verify BrokenPipeError on stdout returns exit code 1."""
    with patch('sys.stdout', _BrokenPipeStream()):
        rc = main(argv=[], extension=_PrintExtension())
    assert rc == 1


def test_broken_pipe_no_command_help():
    """Verify real parser.print_help() on a broken stdout stream returns exit code 1."""
    with patch('ros2cli.cli.add_subparsers_on_demand'):
        with patch('sys.stdout', _BrokenPipeStream()):
            rc = main(argv=[])
    assert rc == 1


def test_broken_pipe_help_flag():
    """Verify --help on a broken stdout stream returns exit code 1."""
    with patch('ros2cli.cli.add_subparsers_on_demand'):
        with patch('sys.stdout', _BrokenPipeStream()):
            rc = main(argv=['--help'])
    assert rc == 1


def test_invalid_argument_preserves_system_exit():
    """Verify SystemExit with non-zero code is not turned into exit code 1."""
    with patch('ros2cli.cli.add_subparsers_on_demand'):
        with patch('sys.stdout', _BrokenPipeStream()):
            with patch('sys.stderr', io.StringIO()):
                with pytest.raises(SystemExit) as exc_info:
                    main(argv=['--nonexistent-flag'])
    assert exc_info.value.code == 2


@pytest.mark.skipif(
    not hasattr(select, 'poll'),
    reason='Requires select.poll to detect broken unbuffered stdout',
)
def test_broken_pipe_unbuffered_stdout():
    """Verify unbuffered stdout broken pipe is detected and returns exit code 1."""
    r_fd, w_fd = os.pipe()
    os.close(r_fd)
    broken_stdout = io.TextIOWrapper(
        io.FileIO(w_fd, 'w', closefd=True),
        encoding='utf-8',
        write_through=True,
    )
    try:
        with patch('sys.stdout', broken_stdout):
            rc = main(argv=[], extension=_PrintExtension())
        assert rc == 1
    finally:
        broken_stdout.close()


@pytest.mark.skipif(
    sys.platform == 'win32',
    reason='Closed-pipe writes on Windows may raise OSError instead of BrokenPipeError',
)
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
    try:
        first_line = proc.stdout.readline()
        assert first_line.startswith(b'line 0 ')
        proc.stdout.close()
        proc.stdout = None
        _, stderr = proc.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.communicate()
        raise
    assert stderr == b''
    assert proc.returncode == 1


@pytest.mark.skipif(
    sys.platform == 'win32',
    reason='Closed-pipe writes on Windows may raise OSError instead of BrokenPipeError',
)
@pytest.mark.parametrize('argv', [[], ['--help']])
def test_broken_pipe_help_subprocess_quiet_exit(argv):
    """Verify help output on a closed pipe exits quietly with status 1."""
    script = (
        'import sys\n'
        'from unittest.mock import patch\n'
        'from ros2cli.cli import main\n'
        'with patch("ros2cli.cli.add_subparsers_on_demand"):\n'
        f'    sys.exit(main(argv={argv!r}))\n'
    )
    env = os.environ.copy()
    env['PYTHONPATH'] = os.pathsep.join(sys.path)
    proc = subprocess.Popen(
        [sys.executable, '-c', script],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        env=env,
    )
    try:
        # Close the read end immediately before the child writes help output.
        proc.stdout.close()
        proc.stdout = None
        _, stderr = proc.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.communicate()
        raise
    assert stderr == b''
    assert proc.returncode == 1
