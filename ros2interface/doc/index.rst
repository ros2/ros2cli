ros2interface
=============

``ros2interface`` provides the ``ros2 interface`` command, used to find the
message, service and action types installed on the system and to see their
definitions.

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
   * - ``list``
     - List all the message, service and action types.
   * - ``packages``
     - List the packages that provide interfaces.
   * - ``package``
     - List the interfaces of one package.
   * - ``show``
     - Print the definition of an interface, including its nested types.
   * - ``proto``
     - Print a YAML prototype of an interface, ready to fill in.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

How it works
------------

``ros2 interface`` does not talk to running nodes: it only reads what is
installed in the sourced workspaces, so it works without a running ROS system.

.. image:: images/interface.png
   :alt: list, packages and package read the interface names from the ament index; show finds the file through the ament index and reads the definition and its nested types; proto imports the generated Python type and prints a default instance

* ``list``, ``packages`` and ``package`` read the ``rosidl_interfaces``
  resources of the ament index.
* ``show`` finds the ``.msg``, ``.srv`` or ``.action`` file of the interface
  in the ``share`` directory of its package and prints it.
  Fields whose type is another message are expanded below the field,
  indented with a tab.
* ``proto`` imports the generated Python type and prints a default instance
  of it as YAML.

Interface types
---------------

Interface types are written ``<package>/<msg|srv|action>/<Name>``, for
example ``geometry_msgs/msg/Twist``, ``turtlesim_msgs/srv/Spawn`` or
``example_interfaces/action/Fibonacci``.

* A service definition has a request and a response, separated by ``---``.
* An action definition has a goal, a result and a feedback, separated by
  ``---``.
