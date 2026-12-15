Tutorials
=========

Rotating the turtle
-------------------

``turtlesim`` offers the ``/turtle1/rotate_absolute`` action, which rotates
the turtle to a given heading.

In a first terminal, start ``turtlesim``:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node

In a second terminal, find the action and its type:

.. code-block:: console

   $ ros2 action list -t
   /turtle1/rotate_absolute [turtlesim_msgs/action/RotateAbsolute]

   $ ros2 action info /turtle1/rotate_absolute
   Action: /turtle1/rotate_absolute
   Type: turtlesim_msgs/action/RotateAbsolute
   Action clients: 0
   Action servers: 1
       /turtlesim

The type tells which fields the goal, the result and the feedback have
(separated by ``---``):

.. code-block:: console

   $ ros2 interface show turtlesim_msgs/action/RotateAbsolute
   # The desired heading in radians
   float32 theta
   ---
   # The angular displacement in radians to the starting position
   float32 delta
   ---
   # The remaining rotation in radians
   float32 remaining

Send a goal to face up (``theta`` is ``π/2``), printing the feedback:

.. code-block:: console

   $ ros2 action send_goal /turtle1/rotate_absolute turtlesim_msgs/action/RotateAbsolute "{theta: 1.57}" --feedback
   Waiting for an action server to become available...
   Sending goal:
        theta: 1.57

   Goal accepted with ID: df0e3ced74dd48d7a719de3b3f105acf

   Feedback:
       remaining: 1.5700000524520874

   Feedback:
       remaining: 1.5540000200271606

   ...

   Feedback:
       remaining: 0.018000006675720215

   Result:
       delta: -1.5520000457763672

   Goal finished with status: SUCCEEDED

The turtle rotates until it faces up:

.. image:: images/turtlesim_rotate.png
   :alt: The turtle before the goal, facing right, and after the goal, facing up

Now send a goal with half a turn, ``{theta: -1.57}``, and press ``Ctrl-C``
before it finishes: the goal is canceled and the turtle stops.

Watching an action with ``echo``
--------------------------------

``ros2 action echo`` always prints the feedback and the status of the goals.
To also see the goal, result and cancel requests, service introspection
must be enabled.
The Fibonacci action server of ``action_tutorials_cpp`` enables it with the
``action_server_configure_introspection`` parameter (``disabled``,
``metadata`` or ``contents``).

In a first terminal, start the server with introspection of the contents:

.. code-block:: console

   $ ros2 run action_tutorials_cpp fibonacci_action_server --ros-args -p action_server_configure_introspection:=contents

In a second terminal, print the goal and result requests:

.. code-block:: console

   $ ros2 action echo /fibonacci -i "GOAL_SERVICE|RESULT_SERVICE" --flow-style

In a third terminal, send a goal:

.. code-block:: console

   $ ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 2}"
   Waiting for an action server to become available...
   Sending goal:
        order: 2

   Goal accepted with ID: 11e164a65a7b452ca81a9214e966e1d2

   Result:
       sequence:
       - 0
       - 1
       - 1

   Goal finished with status: SUCCEEDED

The second terminal shows each request when the server receives it and
each response when the server sends it:

.. code-block:: console

   interface: GOAL_SERVICE
   info:
     event_type: REQUEST_RECEIVED
     stamp:
       sec: 1796919409
       nanosec: 998921663
     client_gid: [1, 15, 220, 42, 47, 12, 227, 0, 0, 0, 0, 0, 0, 0, 19, 4]
     sequence_number: 1
   request: [{goal_id: {uuid: [17, 225, 100, 166, 90, 123, 69, 44, 168, 26, 146, 20, 233, 102, 225, 210]}, goal: {order: 2}}]
   response: []
   ---
   interface: GOAL_SERVICE
   info:
     event_type: RESPONSE_SENT
     ...
   request: []
   response: [{accepted: true, stamp: {sec: 0, nanosec: 0}}]
   ---
   interface: RESULT_SERVICE
   info:
     event_type: REQUEST_RECEIVED
     ...
   request: [{goal_id: {uuid: [17, 225, 100, 166, 90, 123, 69, 44, 168, 26, 146, 20, 233, 102, 225, 210]}}]
   response: []
   ---
   interface: RESULT_SERVICE
   info:
     event_type: RESPONSE_SENT
     ...
   request: []
   response: [{status: 4, result: {sequence: [0, 1, 1]}}]
   ---

``status: 4`` is ``STATUS_SUCCEEDED`` (see ``action_msgs/msg/GoalStatus``).

The parameter can be changed while the server runs.
With ``metadata``, the events are printed with empty ``request`` and
``response``; with ``disabled``, they are not published at all:

.. code-block:: console

   $ ros2 param set /fibonacci_action_server action_server_configure_introspection metadata
   Set parameter successful

Introspection can also be enabled on the action client, which publishes its
own events (``REQUEST_SENT`` and ``RESPONSE_RECEIVED``).
