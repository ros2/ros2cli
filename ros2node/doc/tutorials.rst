Tutorials
=========

Nodes in a namespace
--------------------

Namespaces let you run several copies of the same nodes, for example one per
robot.

In a first terminal, start a talker in the ``/robot1`` namespace:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker --ros-args -r __ns:=/robot1

In a second terminal, start a listener in the same namespace:

.. code-block:: console

   $ ros2 run demo_nodes_py listener --ros-args -r __ns:=/robot1

In a third terminal, list the nodes:

.. code-block:: console

   $ ros2 node list
   /robot1/listener
   /robot1/talker

The namespace is also applied to the relative topic names of the nodes.
``info`` shows that the listener subscribes to ``/robot1/chatter``, while
``/rosout`` and ``/parameter_events`` keep their absolute names:

.. code-block:: console

   $ ros2 node info /robot1/listener
   /robot1/listener
     Subscribers:
       /robot1/chatter: example_interfaces/msg/String
     Publishers:
       /parameter_events: rcl_interfaces/msg/ParameterEvent
       /rosout: rcl_interfaces/msg/Log
     Service Servers:
       /robot1/listener/describe_parameters: rcl_interfaces/srv/DescribeParameters
       /robot1/listener/get_parameter_types: rcl_interfaces/srv/GetParameterTypes
       /robot1/listener/get_parameters: rcl_interfaces/srv/GetParameters
       /robot1/listener/get_type_description: type_description_interfaces/srv/GetTypeDescription
       /robot1/listener/list_parameters: rcl_interfaces/srv/ListParameters
       /robot1/listener/set_parameters: rcl_interfaces/srv/SetParameters
       /robot1/listener/set_parameters_atomically: rcl_interfaces/srv/SetParametersAtomically
     Service Clients:

     Action Servers:

     Action Clients:

.. code-block:: console

   $ ros2 topic list
   /parameter_events
   /robot1/chatter
   /rosout

.. _duplicate-names:

Finding nodes with the same name
--------------------------------

Two nodes with the same full name can break parameters, services and
anything else that uses the node name.

With the nodes of the previous tutorial running, start a second talker in
``/robot1`` in a fourth terminal:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker --ros-args -r __ns:=/robot1

``list`` now warns about it and shows the name twice:

.. code-block:: console

   $ ros2 node list
   WARNING: Be aware that there are nodes in the graph that share an exact name, which can have unintended side effects.
   /robot1/listener
   /robot1/talker
   /robot1/talker

The warning goes to standard error, so it does not get into the output when
it is piped to another command.

``info`` also warns, and only shows one of the nodes:

.. code-block:: console

   $ ros2 node info /robot1/talker
   There are 2 nodes in the graph with the exact name "/robot1/talker". You are seeing information about only one of them.
   /robot1/talker
   ...

Give each node a unique name with ``-r __node:=<name>`` or a different
namespace with ``-r __ns:=<namespace>``.
