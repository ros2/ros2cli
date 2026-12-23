ros2node
========

``ros2node`` provides the ``ros2 node`` command, used to list the nodes in
the ROS graph and to see what each node publishes, subscribes to and offers.

.. toctree::
   :maxdepth: 2

   tutorials
   API reference <modules>

.. list-table::
   :header-rows: 1
   :widths: 15 85

   * - Verb
     - Description
   * - ``list``
     - List the nodes in the graph.
   * - ``info``
     - Show the topics, services and actions of a node.

Both verbs get the graph from the ``ros2`` daemon and accept the common
``--no-daemon``, ``--spin-time`` and ``--use-sim-time`` options (see the
``ros2cli`` documentation).

The examples on this page use the ``talker`` and ``listener`` demo nodes.
Start each one in its own terminal:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker

.. code-block:: console

   $ ros2 run demo_nodes_py listener

Node names
----------

A node is identified by its full name: its namespace followed by its name,
for example ``/talker`` or ``/robot1/talker``.

A node is hidden when its name, or a part of its namespace, starts with
``_``, for example the node of the ``ros2`` daemon.
Hidden nodes are only shown with ``--all`` / ``--include-hidden``.

list
----

List the full names of the nodes, sorted:

.. code-block:: console

   $ ros2 node list
   /listener
   /talker

``-a`` / ``--all``
   Also list hidden nodes:

   .. code-block:: console

      $ ros2 node list -a
      /_ros2cli_daemon_77_04aefce7db6842048ed0be6622003572
      /listener
      /talker

   The temporary node that ``ros2 node list`` creates when it does not use
   the daemon is not listed.

``-c`` / ``--count-nodes``
   Only print the number of nodes.

If several nodes share the same full name, ``list`` prints a warning to
standard error (see :ref:`duplicate-names`).

info
----

Show the subscriptions, publishers, service servers and clients, and action
servers and clients of a node, with their types:

.. image:: images/node_info.png
   :alt: ros2 node info shows the topics a node subscribes to and publishes, its services and its actions

.. code-block:: console

   $ ros2 node info /talker
   /talker
     Subscribers:

     Publishers:
       /chatter: example_interfaces/msg/String
       /parameter_events: rcl_interfaces/msg/ParameterEvent
       /rosout: rcl_interfaces/msg/Log
     Service Servers:
       /talker/describe_parameters: rcl_interfaces/srv/DescribeParameters
       /talker/get_parameter_types: rcl_interfaces/srv/GetParameterTypes
       /talker/get_parameters: rcl_interfaces/srv/GetParameters
       /talker/get_type_description: type_description_interfaces/srv/GetTypeDescription
       /talker/list_parameters: rcl_interfaces/srv/ListParameters
       /talker/set_parameters: rcl_interfaces/srv/SetParameters
       /talker/set_parameters_atomically: rcl_interfaces/srv/SetParametersAtomically
     Service Clients:

     Action Servers:

     Action Clients:

The leading ``/`` of the name can be omitted (``ros2 node info talker``).
An unknown node is reported as an error:

.. code-block:: console

   $ ros2 node info /nope
   Unable to find node '/nope'

Action servers and clients are listed too, for example with the Fibonacci
action server of ``action_tutorials_cpp``:

.. code-block:: console

   $ ros2 node info /fibonacci_action_server
   ...
     Action Servers:
       /fibonacci: example_interfaces/action/Fibonacci
     Action Clients:

``--include-hidden``
   Also show hidden topics, services and actions (names with a part starting
   with ``_``).
   It is also needed to get the information of a hidden node.

   .. code-block:: console

      $ ros2 run demo_nodes_cpp talker --ros-args -r __node:=secret_talker -r chatter:=_secret

   .. code-block:: console

      $ ros2 node info /secret_talker --include-hidden
      /secret_talker
        Subscribers:

        Publishers:
          /_secret: example_interfaces/msg/String
          /parameter_events: rcl_interfaces/msg/ParameterEvent
          /rosout: rcl_interfaces/msg/Log
      ...

When run without a node name in an interactive terminal, ``info`` shows the
list of nodes in `fzf <https://github.com/junegunn/fzf>`_ to choose one.

With ``ros2 --color node info``, or ``ROS2CLI_COLOR_OUTPUT=1``, the output is
colored.
