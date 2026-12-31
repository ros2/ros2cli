ros2cli
=======

``ros2cli`` is the framework behind the ``ros2`` command line tool.
It provides the ``ros2`` executable, the plugin system used by every
``ros2 <command>``, the ``ros2 daemon`` that caches the ROS graph, and a set of
helpers shared by the other command packages (``ros2topic``, ``ros2node``,
``ros2param``, ...).

.. toctree::
   :maxdepth: 2

   tutorials
   API reference <modules>

Usage
-----

.. code-block:: console

   $ ros2 --help
   $ ros2 <command> --help
   $ ros2 <command> <verb> --help

Running ``ros2`` without arguments prints the list of available commands.
The list depends on which command packages are installed.

Global options
^^^^^^^^^^^^^^

These options go between ``ros2`` and the command, for example
``ros2 --color node info /talker``.

``--color``
   Enable colored output.
   It can also be enabled for the whole shell session with
   ``ROS2CLI_COLOR_OUTPUT=1``.
   Color is only used when the output is a terminal; output that is piped or
   redirected to a file never contains color codes.

``--use-python-default-buffering``
   By default ``ros2`` forces line buffering on ``stdout``, so the output of
   commands like ``ros2 topic echo`` appears line by line even when it is
   piped to another program.
   With this option the normal Python buffering is used instead, which is
   affected by ``PYTHONUNBUFFERED`` / ``python3 -u``.

Commands provided by ros2cli
----------------------------

``ros2 daemon``
   Start, stop and query the ``ros2`` daemon.
   See :ref:`daemon`.

``ros2 extension_points``
   List the extension points (entry point groups that commands and verbs can
   register into).
   This command is hidden from ``ros2 --help``.

``ros2 extensions``
   List every installed extension, grouped by extension point.
   This command is hidden from ``ros2 --help``.

.. code-block:: console

   $ ros2 extension_points
   ros2action.verb: The extension point for 'action' verb extensions
   ros2bag.verb: The extension point for 'bag' verb extensions
   ros2cli.command: The extension point for 'command' extensions
   ros2cli.daemon.verb: The extension point for 'daemon' verb extensions
   ...

   $ ros2 extensions
   ros2action.verb
     echo: Echo a action
     find: Find actions from type
   ...
   ros2cli.command
     action: Various action related sub-commands
     bag: Various rosbag related sub-commands
   ...

Both commands accept ``--all`` / ``-a`` to also show the entries that failed
to load (prefixed with ``-``) and ``--verbose`` / ``-v`` to show more details.

How a command is found
----------------------

``ros2`` uses Python
`entry points <https://packaging.python.org/en/latest/specifications/entry-points/>`_
to find its commands and verbs.
Each package registers its classes in its ``setup.py`` and ``ros2`` loads only
what is needed for the given command line.

.. image:: images/architecture.png
   :alt: ros2 topic echo is resolved through the ros2cli.command and ros2topic.verb entry point groups

1. ``ros2`` looks up the command (``topic``) in the ``ros2cli.command`` group.
2. The command looks up the verb (``echo``) in its own group
   (``ros2topic.verb``).
3. The verb's ``main()`` method runs.

Every group that holds extensions must itself be registered in the
``ros2cli.extension_point`` group.
:doc:`tutorials` shows how to add a new command with its own verbs.

.. _daemon:

The ros2 daemon
---------------

Discovering the ROS graph takes some time.
To avoid waiting on every call, most commands ask the ``ros2`` daemon for the
graph instead.
The daemon is a background process with a hidden node that keeps discovering
the graph and answers queries over XML-RPC on
``127.0.0.1``, port ``11511 + ROS_DOMAIN_ID``.

.. image:: images/daemon.png
   :alt: ros2 commands query the daemon over XML-RPC; --no-daemon creates a temporary node

* There is one daemon per ``ROS_DOMAIN_ID``.
* The first command that needs the graph starts the daemon if it is not
  running.
  That first command does not wait for it: it discovers the graph itself
  with a temporary node.
* The daemon stops after two hours without requests.
* The daemon only answers graph queries (node, topic, service and action
  names, types, publishers, subscribers, ...).
  Commands that publish, subscribe or call services always create their own
  node.

.. code-block:: console

   $ ros2 daemon status
   The daemon is not running
   $ ros2 daemon start
   The daemon has been started
   $ ros2 daemon start
   The daemon is already running
   $ ros2 daemon stop
   The daemon has been stopped

``ros2 daemon start`` options:

``--timeout N``
   Stop the daemon after ``N`` seconds without requests (default ``7200``).
   A negative value keeps it running until ``ros2 daemon stop``.

``--debug`` / ``-d``
   Print the daemon log (including every XML-RPC request) to the current
   terminal.

The daemon process shows up as:

.. code-block:: console

   $ ps -eo args | grep ros2-daemon
   /usr/bin/python3 -c from ros2cli.daemon.daemonize import main; main() --name ros2-daemon --ros-domain-id 0 --rmw-implementation rmw_fastrtps_cpp

Common node options
^^^^^^^^^^^^^^^^^^^

Commands that query the graph usually accept these options:

``--no-daemon``
   Do not use (nor start) the daemon; discover the graph with a temporary node.

``--spin-time SPIN_TIME``
   Seconds the temporary node waits for discovery (default ``0.5``).
   Only used when the daemon is not used.

``-s`` / ``--use-sim-time``
   Enable ROS simulation time in the temporary node.

Restart the daemon (``ros2 daemon stop``) if it shows stale information, for
example after changing the network configuration.

If the running daemon was started with a different ``RMW_IMPLEMENTATION``, or
with different values of the environment variables that affect discovery, such
as ``ROS_AUTOMATIC_DISCOVERY_RANGE``, commands do not use it and print a
warning:

.. code-block:: console

   $ RMW_IMPLEMENTATION=rmw_zenoh_cpp ros2 node list
   Warning: the ros2 daemon uses rmw_fastrtps_cpp, not rmw_zenoh_cpp, so it is not used. Run `ros2 daemon stop` to restart it with the current RMW implementation.
   /talker
   $ ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 node list
   Warning: ROS_AUTOMATIC_DISCOVERY_RANGE changed since the ros2 daemon started, so it is not used. Run `ros2 daemon stop` to restart it with the current environment.
   /talker

Environment variables
---------------------

``ROS_DOMAIN_ID``
   Selects the ROS domain and the port of the daemon.

``ROS2CLI_COLOR_OUTPUT``
   Set to a value other than empty or ``0`` to enable colored output
   (same as ``--color``).

``ROS_AUTOMATIC_DISCOVERY_RANGE`` / ``ROS_STATIC_PEERS``
   If discovery is disabled (``ROS_AUTOMATIC_DISCOVERY_RANGE=OFF``) and no
   static peers are set, commands print a warning because their results will
   be empty:

   .. code-block:: console

      $ ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ros2 node list --no-daemon
      Warning: ROS_AUTOMATIC_DISCOVERY_RANGE=OFF with no ROS_STATIC_PEERS configured.
      No discovery mechanism is available. Results will be empty.
      Either:
        - Set ROS_STATIC_PEERS to specify peers explicitly, or
        - Change ROS_AUTOMATIC_DISCOVERY_RANGE to LOCALHOST or SUBNET

Shell completion
----------------

``ros2`` supports tab completion of commands, verbs, options and, for many
verbs, argument values such as topic or node names.
It uses `argcomplete <https://kislyuk.github.io/argcomplete/>`_, which must be
installed (``python3-argcomplete``).

Sourcing the ROS setup file enables completion (scripts are installed for
bash, zsh and fish):

.. code-block:: console

   $ source /opt/ros/rolling/setup.bash
   $ ros2 daemon st<TAB>
   start   status  stop
   $ ros2 topic echo /ch<TAB>
   $ ros2 topic echo /chatter
