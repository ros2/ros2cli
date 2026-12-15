Usage
=====

``ros2 interface`` only reads the installed interfaces, so none of the
examples on this page need a running node.
The lists below are shortened: the full output depends on the packages
installed in the sourced workspaces.

list
----

List all the message, service and action types, grouped by kind:

.. code-block:: console

   $ ros2 interface list
   Messages:
       action_msgs/msg/GoalInfo
       action_msgs/msg/GoalStatus
       action_msgs/msg/GoalStatusArray
       ...
   Services:
       action_msgs/srv/CancelGoal
       composition_interfaces/srv/ListNodes
       ...
   Actions:
       example_interfaces/action/Fibonacci
       ...

``-m``, ``--only-msgs``
   Only list the message types.

``-s``, ``--only-srvs``
   Only list the service types.

``-a``, ``--only-actions``
   Only list the action types.

   .. code-block:: console

      $ ros2 interface list -a
      Actions:
          example_interfaces/action/Fibonacci
          ros2cli_test_interfaces/action/ShortVariedMultiNested
          rosbag2_test_msgdefs/action/BasicAction
          rosbag2_test_msgdefs/action/BasicMsg
          rosbag2_test_msgdefs/action/ComplexActionIdl
          rosbag2_test_msgdefs/action/ComplexActionMsg
          test_msgs/action/Fibonacci
          test_msgs/action/NestedMessage
          tf2_msgs/action/LookupTransform
          turtlesim_msgs/action/RotateAbsolute

These options can be combined: ``ros2 interface list -m -a`` lists the
messages and the actions.

packages
--------

List the packages that provide at least one interface:

.. code-block:: console

   $ ros2 interface packages
   action_msgs
   builtin_interfaces
   composition_interfaces
   example_interfaces
   ...

``-m``, ``--only-msgs``
   Only list the packages that provide messages.

``-s``, ``--only-srvs``
   Only list the packages that provide services.

``-a``, ``--only-actions``
   Only list the packages that provide actions.

   .. code-block:: console

      $ ros2 interface packages -a
      example_interfaces
      ros2cli_test_interfaces
      rosbag2_test_msgdefs
      test_msgs
      tf2_msgs
      turtlesim_msgs

These options can be combined: ``ros2 interface packages -m -s`` lists the
packages that provide messages or services.

package
-------

List the interfaces of one package:

.. code-block:: console

   $ ros2 interface package turtlesim_msgs
   turtlesim_msgs/action/RotateAbsolute
   turtlesim_msgs/msg/Color
   turtlesim_msgs/msg/Pose
   turtlesim_msgs/srv/Kill
   turtlesim_msgs/srv/SetPen
   turtlesim_msgs/srv/Spawn
   turtlesim_msgs/srv/TeleportAbsolute
   turtlesim_msgs/srv/TeleportRelative

``-m``, ``--only-msgs``, ``-s``, ``--only-srvs``, ``-a``, ``--only-actions``
   Only list the messages, services or actions of the package.
   They can be combined.

   .. code-block:: console

      $ ros2 interface package -m -a turtlesim_msgs
      turtlesim_msgs/action/RotateAbsolute
      turtlesim_msgs/msg/Color
      turtlesim_msgs/msg/Pose

An unknown package is reported as an error:

.. code-block:: console

   $ ros2 interface package nope
   Unknown package 'nope'

show
----

Print the definition of an interface, as written in its file:

.. code-block:: console

   $ ros2 interface show turtlesim_msgs/srv/Spawn
   float32 x
   float32 y
   float32 theta
   string name # Optional.  A unique name will be created and returned if this is empty
   ---
   string name

Fields whose type is another message are expanded below the field, indented
with a tab.
The comments of the nested types are not printed:

.. code-block:: console

   $ ros2 interface show geometry_msgs/msg/Twist
   # This expresses velocity in free space broken into its linear and angular parts.

   Vector3  linear
       float64 x
       float64 y
       float64 z
   Vector3  angular
       float64 x
       float64 y
       float64 z

``type``
   The interface type, ``<package>/<msg|srv|action>/<Name>``.

   Without a type, ``show`` lets you pick one interactively from all the
   installed interfaces.
   This needs a terminal.

   With ``-`` the type is read from the standard input, so it can be piped
   from another command:

   .. code-block:: console

      $ ros2 topic type /turtle1/pose | ros2 interface show -
      float32 x
      float32 y
      float32 theta

      float32 linear_velocity
      float32 angular_velocity

``--all-comments``
   Also print the comments of the nested types.

   .. code-block:: console

      $ ros2 interface show geometry_msgs/msg/Twist --all-comments
      # This expresses velocity in free space broken into its linear and angular parts.

      Vector3  linear
          # This represents a vector in free space.

          # This is semantically different than a point.
          # A vector is always anchored at the origin.
          # When a transform is applied to a vector, only the rotational component is applied.

          float64 x
          float64 y
          float64 z
      Vector3  angular
          ...

``--no-comments``
   Print no comments and no empty lines.

   .. code-block:: console

      $ ros2 interface show example_interfaces/action/Fibonacci --no-comments
      int32 order
      ---
      int32[] sequence
      ---
      int32[] sequence

``--all-comments`` and ``--no-comments`` cannot be used together.

Errors are reported for a malformed type, an unknown package or an unknown
interface:

.. code-block:: console

   $ ros2 interface show std_msgs/String
   Invalid name 'std_msgs/String'. Expected three parts separated by '/'

   $ ros2 interface show std_msgs/msg/Nope
   Interface 'msg/Nope' not found in package 'std_msgs'

proto
-----

Print a YAML prototype of an interface, with the default value of every
field.
It is a starting point for the values passed to ``ros2 topic pub``,
``ros2 service call`` or ``ros2 action send_goal``.
The prototype is printed between double quotes so it can be copied as one
argument:

.. code-block:: console

   $ ros2 interface proto geometry_msgs/msg/Twist
   "linear:
     x: 0.0
     y: 0.0
     z: 0.0
   angular:
     x: 0.0
     y: 0.0
     z: 0.0
   "

For a service, ``proto`` prints the request; for an action, it prints the
goal:

.. code-block:: console

   $ ros2 interface proto turtlesim_msgs/action/RotateAbsolute
   "theta: 0.0
   "

``type``
   The interface type, ``<package>/<msg|srv|action>/<Name>``.

``--no-quotes``
   Print the prototype without the double quotes.

   .. code-block:: console

      $ ros2 interface proto turtlesim_msgs/srv/Spawn --no-quotes
      x: 0.0
      y: 0.0
      theta: 0.0
      name: ''

Errors are reported for a malformed type, an unknown package or an unknown
interface:

.. code-block:: console

   $ ros2 interface proto std_msgs/String
   Invalid name 'std_msgs/String'. Expected three parts separated by '/'

   $ ros2 interface proto std_msgs/msg/Nope
   Interface 'msg/Nope' not found in package 'std_msgs'
