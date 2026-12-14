Tutorials
=========

Moving the turtle
-----------------

To publish to a topic you need to know its type and the fields of that type.
``ros2 interface`` gives both.

In a first terminal, start ``turtlesim``:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node

In a second terminal, find the type of the velocity topic and pipe it to
``ros2 interface show``:

.. code-block:: console

   $ ros2 topic type /turtle1/cmd_vel
   geometry_msgs/msg/Twist

   $ ros2 topic type /turtle1/cmd_vel | ros2 interface show -
   # This expresses velocity in free space broken into its linear and angular parts.

   Vector3  linear
       float64 x
       float64 y
       float64 z
   Vector3  angular
       float64 x
       float64 y
       float64 z

Print a prototype of the message to see how the fields are written in YAML:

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

Fill in the fields you need (the others keep their default value) and
publish the message once.
The turtle moves forward while turning left:

.. code-block:: console

   $ ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"
   publisher: beginning loop
   publishing #1: geometry_msgs.msg.Twist(linear=geometry_msgs.msg.Vector3(x=2.0, y=0.0, z=0.0), angular=geometry_msgs.msg.Vector3(x=0.0, y=0.0, z=1.8))

Spawning a second turtle
------------------------

The same steps work for services.
With ``turtlesim`` still running, list the interfaces that ``turtlesim``
provides:

.. code-block:: console

   $ ros2 interface package -s turtlesim_msgs
   turtlesim_msgs/srv/SetPen
   turtlesim_msgs/srv/Spawn
   turtlesim_msgs/srv/TeleportAbsolute
   turtlesim_msgs/srv/Kill
   turtlesim_msgs/srv/TeleportRelative

``/spawn`` uses ``turtlesim_msgs/srv/Spawn``.
Its request is above the ``---`` and its response below:

.. code-block:: console

   $ ros2 service type /spawn | ros2 interface show -
   float32 x
   float32 y
   float32 theta
   string name # Optional.  A unique name will be created and returned if this is empty
   ---
   string name

``proto`` prints the request of a service:

.. code-block:: console

   $ ros2 interface proto turtlesim_msgs/srv/Spawn --no-quotes
   x: 0.0
   y: 0.0
   theta: 0.0
   name: ''

Call the service with the position of the new turtle:

.. code-block:: console

   $ ros2 service call /spawn turtlesim_msgs/srv/Spawn "{x: 2.0, y: 2.0, theta: 0.0, name: 'turtle2'}"
   waiting for service to become available...
   requester: making request: turtlesim_msgs.srv.Spawn_Request(x=2.0, y=2.0, theta=0.0, name='turtle2')

   response:
   turtlesim_msgs.srv.Spawn_Response(name='turtle2')

The first turtle has moved along an arc and ``turtle2`` appears in the
bottom left corner:

.. image:: images/turtlesim_spawn.png
   :alt: turtlesim window with the first turtle at the end of an arc and a second turtle in the bottom left corner
