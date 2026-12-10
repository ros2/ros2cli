Usage
=====

The examples on this page use the talker of ``demo_nodes_cpp``, run as a
component with the logger services enabled, in its own terminal:

.. code-block:: console

   $ ros2 component standalone demo_nodes_cpp demo_nodes_cpp::Talker -e enable_logger_service:=true

levels
------

List the log levels, from the lowest to the highest:

.. code-block:: console

   $ ros2 log levels
   UNSET   : The logger level is not set explicitly and will use the default or inherited level.
   DEBUG   : Debug is for pedantic information, which is useful when debugging issues.
   INFO    : Info is the standard informational level and is used to report expected information.
   WARN    : Warning is for information that may potentially cause issues or possibly unexpected behavior.
   ERROR   : Error is for information that this node cannot resolve.
   FATAL   : Information about an impending node shutdown.

``-v``, ``--value``
   Also print the numeric value of each level.

   .. code-block:: console

      $ ros2 log levels -v
      UNSET   ( 0) : The logger level is not set explicitly and will use the default or inherited level.
      DEBUG   (10) : Debug is for pedantic information, which is useful when debugging issues.
      ...

list
----

List the nodes with the logger services:

.. code-block:: console

   $ ros2 log list
   /talker

get
---

Print the log level of a node:

.. code-block:: console

   $ ros2 log get /talker
   UNSET

``UNSET`` means the logger uses the default level, ``INFO`` unless it was
changed with ``--ros-args --log-level``.

``node_name``
   The node, with or without the leading ``/``.

``-a``, ``--all``
   Print the level of every node with the logger services, after its name,
   instead of one node:

   .. code-block:: console

      $ ros2 log get --all
      /talker: UNSET

set
---

Change the log level of a node:

.. code-block:: console

   $ ros2 log set /talker WARN
   Set logger level successful

   $ ros2 log get /talker
   WARN

The change takes effect at once and lasts until the node stops.
Set ``UNSET`` to go back to the default level.

``node_name``
   The node, with or without the leading ``/``.

``level``
   One of the levels listed by ``ros2 log levels``, in upper or lower case.

``-a``, ``--all``
   Change the level of every node with the logger services, instead of one
   node:

   .. code-block:: console

      $ ros2 log set --all INFO
      /talker: Set logger level successful

Errors of get and set
---------------------

``get`` and ``set`` need either a node name or ``--all``, not both.
Errors are reported for an unknown node, or for a node without the logger
services:

.. code-block:: console

   $ ros2 log get /nope
   Node '/nope' not found

   $ ros2 log get /plain_talker
   Logger service not available for node '/plain_talker'.
   The 'enable_logger_service' node option must be enabled for this node.

watch
-----

Print the log messages of all the nodes, as they are published on
``/rosout``:

.. code-block:: console

   $ ros2 log watch
   [1796945516.363167] [INFO] [talker] : Publishing: 'Hello World: 14'
   [1796945517.363171] [INFO] [talker] : Publishing: 'Hello World: 15'
   ...

Each line has the time of the message, its level (in color), the logger name
and the text.
Nodes keep their last log messages, so ``watch`` first prints the recent
messages published before it started.
Stop it with ``Ctrl-C``.

``--level LEVEL``, ``--log-level LEVEL``
   Only print the messages at or above this level (``DEBUG``, ``INFO``,
   ``WARN``, ``ERROR`` or ``FATAL``, in upper or lower case).

``--logger LOGGER``
   Only print the messages of this logger, for example ``talker`` or
   ``demo.talker`` (the name must match exactly).

``--regex REGEX``, ``--filter REGEX``
   Only print the messages whose text matches this Python regular
   expression.

   .. code-block:: console

      $ ros2 log watch --regex "World: [0-9]*5'"
      [1796945527.363205] [INFO] [talker] : Publishing: 'Hello World: 25'
      ...

``--no-color``
   Do not color the levels.
   The levels are only colored when the output is a terminal.

``--no-timestamp``
   Do not print the time of each message.

   .. code-block:: console

      $ ros2 log watch --no-timestamp --logger talker
      [INFO] [talker] : Publishing: 'Hello World: 25'
      [INFO] [talker] : Publishing: 'Hello World: 26'

``--function-detail``
   Also print the function, file and line that logged each message.

   .. code-block:: console

      $ ros2 log watch --function-detail --logger talker
      [1796945531.363177] [INFO] [talker] [operator()@/home/user/ros2_rolling/src/ros2/demos/demo_nodes_cpp/src/topics/talker.cpp:54] : Publishing: 'Hello World: 29'

``--qos-profile``, ``--qos-depth``, ``--qos-history``, ``--qos-reliability``, ``--qos-durability``, ``--qos-liveliness``, ``--qos-liveliness-lease-duration-seconds``
   The QoS of the subscription to ``/rosout`` (default: the
   ``rosout_default`` profile).

When the RMW implementation supports content filtering, the level and logger
filters are applied by the middleware, so the filtered messages are not even
received.

Common options
--------------

``--debug``
   Given before the verb (``ros2 log --debug watch``), print debug
   information on the standard error, such as whether a content filter is
   used:

   .. code-block:: console

      $ ros2 log --debug watch --logger talker --level INFO
      Content filter enabled: level >= %0 AND name = %1 with parameters ['20', "'talker'"]
      ...

``--no-daemon``, ``--spin-time SPIN_TIME``, ``-s``, ``--use-sim-time``
   For ``list``, ``get`` and ``set``: the usual options to find the nodes
   (see the ``ros2cli`` documentation).
   ``watch`` accepts ``--spin-time`` and ``--use-sim-time``.
