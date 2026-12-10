Tutorials
=========

Working with the daemon
-----------------------

In a first terminal, start a talker:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker

In a second terminal, start a listener:

.. code-block:: console

   $ ros2 run demo_nodes_py listener

Run the rest of the commands in a third terminal.
The daemon is not running yet.
The first ``ros2 node list`` discovers the graph by itself and starts the
daemon in the background:

.. code-block:: console

   $ ros2 daemon status
   The daemon is not running
   $ ros2 node list
   /listener
   /talker
   $ ros2 daemon status
   The daemon is running

The next calls get the graph from the daemon and are faster than discovering
it again with ``--no-daemon``:

.. code-block:: console

   $ time ros2 node list
   ...
   real    0m0.234s
   $ time ros2 node list --no-daemon
   ...
   real    0m1.182s

If the result looks stale, stop the daemon; the next command starts a new one:

.. code-block:: console

   $ ros2 daemon stop
   The daemon has been stopped

To keep the daemon running until it is stopped, start it with a negative
timeout:

.. code-block:: console

   $ ros2 daemon start --timeout -1
   The daemon has been started

Adding a new command
--------------------

This tutorial creates a ``ros2 hello`` command with two verbs:

* ``ros2 hello world [name]`` prints a greeting.
* ``ros2 hello nodes`` greets every node in the ROS graph, using the daemon
  like the built-in commands.

Package layout
^^^^^^^^^^^^^^

Create an ``ament_python`` package in your workspace:

.. code-block:: text

   ros2hello/
   ├── package.xml
   ├── resource/ros2hello        (empty file)
   ├── setup.py
   └── ros2hello/
       ├── __init__.py           (empty file)
       ├── command/
       │   ├── __init__.py       (empty file)
       │   └── hello.py
       └── verb/
           ├── __init__.py
           ├── nodes.py
           └── world.py

``package.xml``:

.. code-block:: xml

   <?xml version="1.0"?>
   <package format="3">
     <name>ros2hello</name>
     <version>0.0.1</version>
     <description>Example ros2 command.</description>
     <maintainer email="you@example.com">You</maintainer>
     <license>Apache-2.0</license>

     <exec_depend>ros2cli</exec_depend>

     <export>
       <build_type>ament_python</build_type>
     </export>
   </package>

Registering the entry points
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``setup.py`` registers three things:

* the ``hello`` command in the ``ros2cli.command`` group,
* a new extension point, ``ros2hello.verb``, for the verbs of ``hello``,
* the two verbs in that new group.

.. code-block:: python

   from setuptools import find_packages
   from setuptools import setup

   setup(
       name='ros2hello',
       version='0.0.1',
       packages=find_packages(),
       data_files=[
           ('share/ament_index/resource_index/packages', ['resource/ros2hello']),
           ('share/ros2hello', ['package.xml']),
       ],
       install_requires=['ros2cli'],
       zip_safe=True,
       entry_points={
           'ros2cli.command': [
               'hello = ros2hello.command.hello:HelloCommand',
           ],
           'ros2cli.extension_point': [
               'ros2hello.verb = ros2hello.verb:VerbExtension',
           ],
           'ros2hello.verb': [
               'world = ros2hello.verb.world:WorldVerb',
               'nodes = ros2hello.verb.nodes:NodesVerb',
           ],
       },
   )

The command
^^^^^^^^^^^

``ros2hello/command/hello.py`` adds the verbs as sub-commands and runs the
selected one.
The first line of the docstring is the description shown in ``ros2 --help``.

.. code-block:: python

   from ros2cli.command import add_subparsers_on_demand
   from ros2cli.command import CommandExtension


   class HelloCommand(CommandExtension):
       """Say hello to the ROS graph."""

       def add_arguments(self, parser, cli_name):
           self._subparser = parser
           add_subparsers_on_demand(
               parser, cli_name, '_verb', 'ros2hello.verb', required=False)

       def main(self, *, parser, args):
           if not hasattr(args, '_verb'):
               self._subparser.print_help()
               return 0
           return args._verb.main(args=args)

The verbs
^^^^^^^^^

``ros2hello/verb/__init__.py`` defines the base class of the verbs (the
extension point registered above):

.. code-block:: python

   from ros2cli.plugin_system import PLUGIN_SYSTEM_VERSION
   from ros2cli.plugin_system import satisfies_version


   class VerbExtension:
       """The extension point for 'hello' verb extensions."""

       NAME = None
       EXTENSION_POINT_VERSION = '0.1'

       def __init__(self):
           super(VerbExtension, self).__init__()
           satisfies_version(PLUGIN_SYSTEM_VERSION, '^0.1')

       def add_arguments(self, parser, cli_name):
           pass

       def main(self, *, args):
           raise NotImplementedError()

``ros2hello/verb/world.py`` uses plain ``argparse`` arguments:

.. code-block:: python

   from ros2hello.verb import VerbExtension


   class WorldVerb(VerbExtension):
       """Print a greeting."""

       def add_arguments(self, parser, cli_name):
           parser.add_argument(
               'name', nargs='?', default='world', help='Who to greet')

       def main(self, *, args):
           print(f'Hello, {args.name}!')

``ros2hello/verb/nodes.py`` uses ``NodeStrategy``, which gets the graph from
the daemon when it is running and from a temporary node otherwise.
``add_arguments`` from ``ros2cli.node.strategy`` adds the common
``--no-daemon``, ``--spin-time`` and ``--use-sim-time`` options.

.. code-block:: python

   from ros2cli.node.strategy import add_arguments as add_strategy_node_arguments
   from ros2cli.node.strategy import NodeStrategy
   from ros2hello.verb import VerbExtension


   class NodesVerb(VerbExtension):
       """Say hello to every node in the graph."""

       def add_arguments(self, parser, cli_name):
           add_strategy_node_arguments(parser)

       def main(self, *, args):
           with NodeStrategy(args) as node:
               names = node.get_node_names_and_namespaces()
           for name, namespace in sorted(names):
               if name.startswith('_'):
                   # skip hidden nodes, such as the ros2cli daemon
                   continue
               print(f'Hello, {namespace.rstrip("/")}/{name}!')

Building and running
^^^^^^^^^^^^^^^^^^^^

.. code-block:: console

   $ colcon build --packages-select ros2hello
   $ source install/setup.bash

The new command shows up in ``ros2 --help`` and has its own help:

.. code-block:: console

   $ ros2 --help | grep hello
     hello      Say hello to the ROS graph

   $ ros2 hello
   usage: ros2 hello [-h]
                     Call `ros2 hello <command> -h` for more detailed usage. ...

   Say hello to the ROS graph

   options:
     -h, --help            show this help message and exit

   Commands:
     nodes  Say hello to every node in the graph
     world  Print a greeting

     Call `ros2 hello <command> -h` for more detailed usage.

Run the verbs:

.. code-block:: console

   $ ros2 hello world
   Hello, world!
   $ ros2 hello world Alice
   Hello, Alice!

Start a talker and a listener, each one in its own terminal:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker

.. code-block:: console

   $ ros2 run demo_nodes_py listener

Then, in another terminal (with the workspace sourced), greet them:

.. code-block:: console

   $ ros2 hello nodes
   Hello, /listener!
   Hello, /talker!

   $ ros2 hello nodes -h
   usage: ros2 hello nodes [-h] [--spin-time SPIN_TIME] [-s] [--no-daemon]

   Say hello to every node in the graph

   options:
     -h, --help            show this help message and exit
     --spin-time SPIN_TIME
                           Spin time in seconds to wait for discovery (only
                           applies when not using an already running daemon)
     -s, --use-sim-time    Enable ROS simulation time
     --no-daemon           Do not spawn nor use an already running daemon

The new extension point and its verbs are also listed by
``ros2 extension_points`` and ``ros2 extensions``:

.. code-block:: console

   $ ros2 extension_points | grep hello
   ros2hello.verb: The extension point for 'hello' verb extensions
   $ ros2 extensions
   ...
   ros2hello.verb
     nodes: Say hello to every node in the graph
     world: Print a greeting
   ...

Tab completion works for the new command too (``ros2 hello <TAB>``).
