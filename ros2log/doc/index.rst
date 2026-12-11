ros2log
=======

``ros2log`` provides the ``ros2 log`` command, used to watch the log
messages of a running ROS system and to change the log level of a node
while it runs.

.. toctree::
   :maxdepth: 2

   usage
   tutorials
   API reference <modules>

Verbs
-----

.. list-table::
   :header-rows: 1
   :widths: 15 85

   * - Verb
     - Description
   * - ``levels``
     - List the log levels, from ``UNSET`` to ``FATAL``.
   * - ``list``
     - List the nodes whose log level can be read and changed.
   * - ``get``
     - Print the log level of a node, or of all of them.
   * - ``set``
     - Change the log level of a node, or of all of them.
   * - ``watch``
     - Print the log messages of all nodes as they are published, with
       filters.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

How it works
------------

.. image:: images/log.png
   :alt: get and set call the get_logger_levels and set_logger_levels services of a node, which read and change the level of its logger; list finds the nodes with both services; every node publishes its log messages on /rosout, which watch subscribes to and filters

* Every node publishes its log messages on the ``/rosout`` topic
  (``rcl_interfaces/msg/Log``).
  ``watch`` subscribes to it, so it shows the messages of all nodes, and
  filters them by level, logger name and text.
* A node only publishes the messages at or above the level of its logger.
  ``get`` and ``set`` read and change that level through two services of the
  node, ``<node>/get_logger_levels`` and ``<node>/set_logger_levels``.
  ``list`` shows the nodes that have both services.

Logger services
---------------

The logger services are disabled by default.
A node only has them when it is created with the ``enable_logger_service``
node option, for example
``rclcpp::NodeOptions().enable_logger_service(true)`` in C++ or
``Node('talker', enable_logger_service=True)`` in Python.
A component gets them when it is loaded with
``-e enable_logger_service:=true``
(see ``ros2 component load`` and ``ros2 component standalone``).

``watch`` works with every node, with or without these services.

Logger names
------------

The logger of a node is named after the node, without the leading ``/`` and
with ``.`` instead of ``/``: the logger of ``/demo/talker`` is
``demo.talker``.
``get`` and ``set`` read and change this logger.
``watch --logger`` filters by this name.
