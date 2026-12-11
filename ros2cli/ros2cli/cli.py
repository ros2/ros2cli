# Copyright 2016-2017 Dirk Thomas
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

import argparse
import builtins
import functools
import io
import os
import select
import signal
import sys

from rclpy.executors import ExternalShutdownException

from ros2cli.color import ColorState
from ros2cli.command import add_subparsers_on_demand


def _redirect_stdout_to_devnull():
    try:
        devnull = os.open(os.devnull, os.O_WRONLY)
    except OSError:
        return
    try:
        os.dup2(devnull, sys.stdout.fileno())
    except (AttributeError, io.UnsupportedOperation, ValueError, OSError):
        pass
    finally:
        os.close(devnull)


def _is_stdout_broken_pipe():
    if not hasattr(select, 'poll'):
        return False
    try:
        fd = sys.stdout.fileno()
    except (AttributeError, io.UnsupportedOperation, ValueError):
        return False
    try:
        poller = select.poll()
        poller.register(fd, select.POLLERR)
        return bool(poller.poll(0))
    except OSError:
        return False


def _silence_broken_pipe():
    """
    Silence a broken stdout pipe by redirecting it to ``os.devnull``.

    :return: ``True`` if ``sys.stdout`` is broken and was silenced,
      ``False`` otherwise.
    """
    if sys.stdout is None or getattr(sys.stdout, 'closed', False):
        return False
    try:
        sys.stdout.flush()
    except BrokenPipeError:
        _redirect_stdout_to_devnull()
        return True
    if _is_stdout_broken_pipe():
        _redirect_stdout_to_devnull()
        return True
    return False


def main(*, script_name='ros2', argv=None, description=None, extension=None):
    if description is None:
        description = f'{script_name} is an extensible command-line tool ' \
            'for ROS 2.'

    # top level parser
    parser = argparse.ArgumentParser(
        description=description,
        formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        '--use-python-default-buffering',
        action='store_true',
        default=False,
        help=(
            'Do not force line buffering in stdout and instead use the python default buffering, '
            'which might be affected by PYTHONUNBUFFERED/-u and depends on whatever stdout is '
            'interactive or not'))
    parser.add_argument(
        '--color',
        action='store_true',
        default=False,
        help=(
            'Enable color output. '
            'Color can also be enabled persistently by setting the '
            'ROS2CLI_COLOR_OUTPUT=1 environment variable.'))

    # add arguments for command extension(s)
    if extension:
        extension.add_arguments(parser, script_name)
    else:
        # get command entry points as needed
        selected_extension_key = '_command'
        add_subparsers_on_demand(
            parser, script_name, selected_extension_key, 'ros2cli.command',
            # hide the special commands in the help
            hide_extensions=['extension_points', 'extensions'],
            required=False, argv=argv)

    # register argcomplete hook if available
    try:
        from argcomplete import autocomplete
    except ImportError:
        pass
    else:
        autocomplete(parser, exclude=['-h', '--help'], always_complete_options=False)

    # parse the command line arguments
    try:
        args = parser.parse_args(args=argv)
    except SystemExit as e:
        if _silence_broken_pipe() and e.code in (None, 0):
            return 1
        raise

    # apply color setting: --color flag takes precedence over ROS2CLI_COLOR_OUTPUT.
    ColorState.set_from_args(args.color)

    if not args.use_python_default_buffering:
        # Make the output always line buffered.
        # TextIoWrapper has a reconfigure() method, call that if available.
        # https://docs.python.org/3/library/io.html#io.TextIOWrapper.reconfigure
        try:
            sys.stdout.reconfigure(line_buffering=True)
        except AttributeError:
            # if stdout is not a TextIoWrapper instance, or we're using python older than 3.7,
            # force line buffering by patching print
            builtins.print = functools.partial(print, flush=True)

    if extension is None:
        # get extension identified by the passed command (if available)
        extension = getattr(args, selected_extension_key, None)

    # handle the case that no command was passed
    if extension is None:
        parser.print_help()
        if _silence_broken_pipe():
            return 1
        return 0

    # call the main method of the extension
    try:
        rc = extension.main(parser=parser, args=args)
    except KeyboardInterrupt:
        rc = signal.SIGINT
    except ExternalShutdownException:
        rc = signal.SIGTERM
    except BrokenPipeError:
        if not _silence_broken_pipe():
            raise
        rc = 1
    except RuntimeError as e:
        rc = str(e)
    else:
        if _silence_broken_pipe() and rc in (None, 0):
            rc = 1
    return rc
