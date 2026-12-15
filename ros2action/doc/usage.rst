Usage
=====

The examples on this page use the ``turtlesim`` node and the Fibonacci
action server of ``action_tutorials_cpp``.
Start each one in its own terminal:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node

.. code-block:: console

   $ ros2 run action_tutorials_cpp fibonacci_action_server

list
----

List the actions in the ROS graph:

.. code-block:: console

   $ ros2 action list
   /fibonacci
   /turtle1/rotate_absolute

``-t``, ``--show-types``
   Also print the type of each action.

   .. code-block:: console

      $ ros2 action list -t
      /fibonacci [example_interfaces/action/Fibonacci]
      /turtle1/rotate_absolute [turtlesim_msgs/action/RotateAbsolute]

``-c``, ``--count-actions``, ``--count``
   Only print the number of actions.

   .. code-block:: console

      $ ros2 action list -c
      2

info
----

Show the type of an action and the nodes with an action client or an action
server for it:

.. code-block:: console

   $ ros2 action info /turtle1/rotate_absolute
   Action: /turtle1/rotate_absolute
   Type: turtlesim_msgs/action/RotateAbsolute
   Action clients: 0
   Action servers: 1
       /turtlesim

``-t``, ``--show-types``
   Print the action type next to each client and server.

   .. code-block:: console

      $ ros2 action info /turtle1/rotate_absolute -t
      Action: /turtle1/rotate_absolute
      Type: turtlesim_msgs/action/RotateAbsolute
      Action clients: 0
      Action servers: 1
          /turtlesim [turtlesim_msgs/action/RotateAbsolute]

``-c``, ``--count``
   Only print the number of clients and servers.

   .. code-block:: console

      $ ros2 action info /turtle1/rotate_absolute -c
      Action: /turtle1/rotate_absolute
      Type: turtlesim_msgs/action/RotateAbsolute
      Action clients: 0
      Action servers: 1

``-v``, ``--verbose``
   For each client and server, print the node, the type, and the GIDs and
   QoS profiles of the underlying services and topics:

   .. code-block:: console

      $ ros2 action info /fibonacci -v
      Action: /fibonacci
      Type: example_interfaces/action/Fibonacci
      Action clients: 0
      Action servers: 1
      Node name: fibonacci_action_server
      Node namespace: /
      Action type: example_interfaces/action/Fibonacci
      Endpoint type: SERVER
      Goal service:
        Service type: example_interfaces/action/Fibonacci_SendGoal
        ...
      Cancel service:
        Service type: action_msgs/srv/CancelGoal
        ...
      Result service:
        Service type: example_interfaces/action/Fibonacci_GetResult
        ...
      Feedback topic:
        Topic type: example_interfaces/action/Fibonacci_FeedbackMessage
        ...
      Status topic:
        Topic type: action_msgs/msg/GoalStatusArray
        ...

``list``, ``info``, ``type`` and ``find`` also accept ``--no-daemon``,
``--spin-time`` and ``--use-sim-time`` (see the ``ros2cli`` documentation).

type
----

Print the type of an action:

.. code-block:: console

   $ ros2 action type /turtle1/rotate_absolute
   turtlesim_msgs/action/RotateAbsolute

An action that does not exist is reported:

.. code-block:: console

   $ ros2 action type /nope
   Unknown action '/nope'

find
----

List the actions of a given type:

.. code-block:: console

   $ ros2 action find example_interfaces/action/Fibonacci
   /fibonacci

``-c``, ``--count-actions``, ``--count``
   Only print the number of actions.

   .. code-block:: console

      $ ros2 action find example_interfaces/action/Fibonacci -c
      1

send_goal
---------

Send a goal and wait for the result.
The goal is given in YAML, with the fields of the goal part of the action
type (see ``ros2 interface show <type>``):

.. code-block:: console

   $ ros2 action send_goal /turtle1/rotate_absolute turtlesim_msgs/action/RotateAbsolute "{theta: 1.57}"
   Waiting for an action server to become available...
   Sending goal:
        theta: 1.57

   Goal accepted with ID: 821cb1af79ef4f5183e82bbcc75de851

   Result:
       delta: -1.5520000457763672

   Goal finished with status: SUCCEEDED

The fields that are not given keep their default value.
Without a goal, ``{}`` is sent.

Press ``Ctrl-C`` while the goal is running to cancel it.

``-f``, ``--feedback``
   Print the feedback messages of the goal.

   .. code-block:: console

      $ ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 3}" --feedback
      Waiting for an action server to become available...
      Sending goal:
           order: 3

      Goal accepted with ID: 918aace5b20e444ab85c6fb6a1834a9e

      Feedback:
          sequence:
          - 0
          - 1
          - 1

      Feedback:
          sequence:
          - 0
          - 1
          - 1
          - 2

      Result:
          sequence:
          - 0
          - 1
          - 1
          - 2

      Goal finished with status: SUCCEEDED

``--stdin``
   Read the goal from the standard input instead of the command line.

   .. code-block:: console

      $ echo "order: 2" | ros2 action send_goal --stdin /fibonacci example_interfaces/action/Fibonacci

``-t N``, ``--timeout N``
   Seconds to wait for each step: the action server to be available, the
   goal to be accepted and the result to arrive.
   By default it waits forever.

   .. code-block:: console

      $ ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 10}" -t 3
      Waiting for an action server to become available...
      Sending goal:
           order: 10

      Goal accepted with ID: 75a5adf8126b451e8fc2fabe24ef5d43

      Timed out waiting for result after 3 seconds.

The action server can reject a goal.
The Fibonacci server rejects orders bigger than 46:

.. code-block:: console

   $ ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 60}"
   Waiting for an action server to become available...
   Sending goal:
        order: 60

   Goal was rejected.

echo
----

Print what happens on an action until ``Ctrl-C``.
Each message is printed with the interface it comes from:

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Interface
     - Messages
   * - ``GOAL_SERVICE``
     - Goal requests and responses (accepted or not).
   * - ``RESULT_SERVICE``
     - Result requests and responses.
   * - ``CANCEL_SERVICE``
     - Cancel requests and responses.
   * - ``FEEDBACK_TOPIC``
     - Feedback of the goals.
   * - ``STATUS_TOPIC``
     - Status of all the goals of the action server.

The three ``*_SERVICE`` interfaces are only printed when service
introspection is enabled on the action server or client.
See :doc:`tutorials` for an example.

.. code-block:: console

   $ ros2 action echo /fibonacci
   interface: FEEDBACK_TOPIC
   goal_id:
     uuid:
     - 63
     ...
   feedback:
     sequence:
     - 0
     - 1
     - 1
   ---

The action type is found in the ROS graph.
Give it as second argument if the action is not running yet:

.. code-block:: console

   $ ros2 action echo /fibonacci example_interfaces/action/Fibonacci

``-i``, ``--interfaces``
   Only print some interfaces.
   Separate several interfaces with ``|``; the names are not case sensitive.

   .. code-block:: console

      $ ros2 action echo /fibonacci -i "GOAL_SERVICE|FEEDBACK_TOPIC"

``--csv``
   Print the fields of each message separated by commas.

   .. code-block:: console

      $ ros2 action echo /fibonacci -i feedback_topic --csv
      interface: FEEDBACK_TOPIC
      250,22,162,53,83,91,75,25,186,111,97,205,255,153,46,138,0,1,1

``--flow-style``
   Print the arrays on one line:

   .. code-block:: console

      $ ros2 action echo /fibonacci -i feedback_topic --flow-style
      interface: FEEDBACK_TOPIC
      goal_id:
        uuid: [22, 92, 67, 251, 196, 51, 68, 56, 149, 173, 56, 246, 181, 252, 97, 14]
      feedback:
        sequence: [0, 1, 1]
      ---

``--no-arr``, ``--no-str``
   Do not print the array or string fields.

   .. code-block:: console

      $ ros2 action echo /fibonacci -i feedback_topic --no-arr
      interface: FEEDBACK_TOPIC
      goal_id:
        uuid: '<array type: uint8[16]>'
      feedback:
        sequence: '<sequence type: int32, length: 3>'
      ---

``-l N``, ``--truncate-length N``, ``-f``, ``--full-length``
   Arrays, bytes and strings longer than ``N`` (``128`` by default) are
   truncated; ``--full-length`` prints them complete.

QoS options
   ``--qos-profile``, ``--qos-reliability``, ``--qos-durability``,
   ``--qos-depth``, ``--qos-history``, ``--qos-liveliness`` and
   ``--qos-liveliness-lease-duration-seconds`` set the QoS of the
   subscriptions to the service events (``services_default`` by default).
