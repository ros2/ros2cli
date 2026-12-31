# Copyright 2021 Open Source Robotics Foundation, Inc.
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

from argparse import ArgumentTypeError
import functools
import hashlib
import inspect
import os
import shutil
import subprocess
import sys
import time

from typing import Dict
from typing import Optional


def get_ros_domain_id():
    # An empty ROS_DOMAIN_ID means the default domain, as in rcl.
    string = os.environ.get('ROS_DOMAIN_ID') or '0'
    try:
        value = int(string)
        return value
    except ValueError:
        raise ValueError(
            f'ROS_DOMAIN_ID must be an integer or unset (defaults to 0), got {string!r}'
        )


def is_security_enabled() -> bool:
    """
    Check whether ROS 2 security is enabled for this process.

    This mirrors rcl, which enables security only when the
    ``ROS_SECURITY_ENABLE`` environment variable is exactly ``true``.
    """
    return os.environ.get('ROS_SECURITY_ENABLE', '') == 'true'


# Variables read at startup that change which nodes a process discovers.
# ROS_DOMAIN_ID is not listed because each domain has its own daemon.
DISCOVERY_ENVIRONMENT_VARIABLES = (
    'CYCLONEDDS_URI',
    'FASTDDS_BUILTIN_TRANSPORTS',
    'FASTDDS_DEFAULT_PROFILES_FILE',
    'FASTDDS_ENVIRONMENT_FILE',
    'RMW_CONNEXT_INITIAL_PEERS',
    'ROS2_EASY_MODE',
    'ROS_AUTOMATIC_DISCOVERY_RANGE',
    'ROS_DISCOVERY_SERVER',
    'ROS_SECURITY_ENABLE',
    'ROS_STATIC_PEERS',
    'ROS_SUPER_CLIENT',
    'ZENOH_CONFIG_OVERRIDE',
    'ZENOH_SESSION_CONFIG_URI',
)


def get_discovery_environment() -> Dict[str, str]:
    """
    Get a digest of each environment variable that affects discovery.

    Digests are enough to find differences, and avoid sharing values that may
    contain credentials with other local processes.
    """
    values = {name: os.environ.get(name, '') for name in DISCOVERY_ENVIRONMENT_VARIABLES}
    # Different values with the same meaning
    values['ROS_AUTOMATIC_DISCOVERY_RANGE'] = values['ROS_AUTOMATIC_DISCOVERY_RANGE'] or 'SUBNET'
    values['ROS_SECURITY_ENABLE'] = str(is_security_enabled())
    return {
        name: hashlib.sha256(os.fsencode(value)).hexdigest()
        for name, value in values.items()}


def wait_for(predicate, timeout, period=0.1):
    """
    Wait for a predicate to evaluate to `True`.

    :param timeout: duration, in seconds, to wait
      for the predicate to evaluate to `True`.
      Non-positive durations will result in an
      indefinite wait.
    :param period: predicate evaluation period,
      in seconds.
    :return: predicate result
    """
    if timeout < 0:
        timeout = float('+inf')
    deadline = time.time() + timeout
    while not predicate():
        if time.time() > deadline:
            return predicate()
        time.sleep(period)
    return True


def bind(func, *args, **kwargs):
    """
    Bind a function with a set of arguments.

    A functools.partial equivalent that is actually a function.
    """
    partial = functools.partial(func, *args, **kwargs)

    @functools.wraps(func)
    def wrapper(*args, **kwargs):
        return partial(*args, **kwargs)
    wrapper.__signature__ = inspect.signature(func)
    return wrapper


def pretty_print_call(func, *args, **kwargs):
    """
    Print a function invocation.

    See `before_invocation` for usage as a hook.
    """
    name = func.__name__
    arguments = ', '.join(
        [f'{v!r}' for v in args] +
        [f'{k}={v!r}' for k, v in kwargs.items()]
    )
    print(f'{name}({arguments})')


def before_invocation(func, hook):
    """
    Invoke a `hook` before every `func` invocation.

    `hook` may take no arguments or take the `func`
    and arbitrary positional and keyword arguments.
    """
    signature = inspect.signature(hook)
    if len(signature.parameters) > 0:
        @functools.wraps(func)
        def wrapper(*args, **kwargs):
            hook(func, *args, **kwargs)
            return func(*args, **kwargs)
    else:
        @functools.wraps(func)
        def wrapper(*args, **kwargs):
            hook()
            return func(*args, **kwargs)
    wrapper.__signature__ = inspect.signature(func)
    return wrapper


def unsigned_int(string):
    try:
        value = int(string)
    except ValueError:
        value = -1
    if value < 0:
        raise ArgumentTypeError('value must be non-negative integer')
    return value


def collect_stdin():
    lines = b''
    while True:
        line = sys.stdin.buffer.readline()
        if not line:
            break
        lines += line
    return lines


# Module-level flag to ensure the discovery warning is only shown once per process
_discovery_warning_shown = False


def check_discovery_configuration():
    """
    Check for invalid ROS discovery configuration and print warning if needed.

    Warns when ROS_AUTOMATIC_DISCOVERY_RANGE=OFF is set without ROS_STATIC_PEERS,
    which results in no discovery mechanism being available.

    The warning is only shown once per process to avoid duplicate warnings
    when multiple nodes are created.
    """
    global _discovery_warning_shown

    # Skip if warning has already been shown
    if _discovery_warning_shown:
        return

    discovery_range = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', '')
    static_peers = os.environ.get('ROS_STATIC_PEERS', '')

    if discovery_range == 'OFF' and not static_peers.strip():
        print(
            'Warning: ROS_AUTOMATIC_DISCOVERY_RANGE=OFF with no ROS_STATIC_PEERS configured.\n'
            'No discovery mechanism is available. Results will be empty.\n'
            'Either:\n'
            '  - Set ROS_STATIC_PEERS to specify peers explicitly, or\n'
            '  - Change ROS_AUTOMATIC_DISCOVERY_RANGE to LOCALHOST or SUBNET',
            file=sys.stderr
        )
        _discovery_warning_shown = True


def get_rmw_additional_env(rmw_implementation: str) -> Dict[str, str]:
    """Get a dictionary of additional environment variables based on rmw."""
    if rmw_implementation == 'rmw_zenoh_cpp':
        return {
            'RMW_IMPLEMENTATION': rmw_implementation,
            'RUST_LOG': 'z=error'
        }
    else:
        return {
            'RMW_IMPLEMENTATION': rmw_implementation,
        }


def interactive_select(
    items: list[str],
    prompt: str = 'Select an item:'
) -> Optional[str]:
    """
    Launch interactive fuzzy search using fzf to select from a list of items.

    :param items: List of items to select from
    :param prompt: Prompt message to display in fzf
    :return: Selected item or None if user cancelled or fzf not available
    """
    if not items:
        print('No items available to select from.', file=sys.stderr)
        return None

    # Check if we're in an interactive terminal
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        print('Error: Interactive selection requires a TTY terminal.', file=sys.stderr)
        return None

    # Check if fzf is available
    if shutil.which('fzf') is None:
        print(
            'Error: fzf is not installed...',
            file=sys.stderr
        )
        return None

    try:
        # Launch fzf with items as input
        process = subprocess.Popen(
            ['fzf', '--prompt', prompt + ' ', '--height', '40%', '--reverse'],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True
        )

        try:
            # Send items to fzf
            stdout, _ = process.communicate(input='\n'.join(items))
        except KeyboardInterrupt:
            # Handle Ctrl+C gracefully to avoid leaving terminal in bad state
            process.terminate()
            process.wait()
            # Reset terminal to normal mode after fzf interruption
            subprocess.run(['stty', 'sane'], check=False)
            return None
        finally:
            # Ensure terminal is restored even if an exception occurs
            if process.poll() is None:
                process.terminate()
                process.wait()
            subprocess.run(['stty', 'sane'], check=False)

        # Check if user cancelled (Ctrl-C or ESC)
        if process.returncode != 0:
            return None

        # Return selected item (strip newline)
        selected = stdout.strip()
        return selected if selected else None

    except (OSError, subprocess.SubprocessError) as e:
        print(f'Error during interactive selection: {e}', file=sys.stderr)
        return None
