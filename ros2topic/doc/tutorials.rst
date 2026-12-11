Tutorials
=========

Inspecting a running system
---------------------------

In a first terminal, start a talker:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker

In a second terminal, start a listener:

.. code-block:: console

   $ ros2 run demo_nodes_py listener

Run the rest of the commands in a third terminal.
List the topics with their types:

.. code-block:: console

   $ ros2 topic list -t
   /chatter [example_interfaces/msg/String]
   /parameter_events [rcl_interfaces/msg/ParameterEvent]
   /rosout [rcl_interfaces/msg/Log]

See who publishes and subscribes to ``/chatter``:

.. code-block:: console

   $ ros2 topic info /chatter
   Type: example_interfaces/msg/String
   Publisher count: 1
   Subscription count: 1

Print one message:

.. code-block:: console

   $ ros2 topic echo /chatter --once
   data: 'Hello World: 14'
   ---

Check the publishing rate (stop it with :kbd:`Ctrl-C`):

.. code-block:: console

   $ ros2 topic hz /chatter
   average rate: 1.000
   	min: 1.000s max: 1.000s std dev: 0.00000s window: 1

Publish your own message to the listener.
Use the same type as the listener, otherwise ``pub`` keeps waiting for a
matching subscription:

.. code-block:: console

   $ ros2 topic pub --once /chatter example_interfaces/msg/String 'data: Hello from the command line'
   publisher: beginning loop
   publishing #1: example_interfaces.msg.String(data='Hello from the command line')

The listener terminal shows:

.. code-block:: console

   [INFO] [1796857089.979559630] [listener]: I heard: [Hello from the command line]

Saving and replaying messages
-----------------------------

With the talker from the previous tutorial running, save one message to a
file:

.. code-block:: console

   $ ros2 topic echo /chatter --once > message.yaml
   $ cat message.yaml
   data: 'Hello World: 4'
   ---

Publish it again, on another topic:

.. code-block:: console

   $ ros2 topic pub -w 0 /copy example_interfaces/msg/String --yaml-file message.yaml
   publisher: beginning loop
   publishing #1: example_interfaces.msg.String(data='Hello World: 4')

A file with several documents is published one document per message, at
``--rate`` (see :doc:`usage`).

.. _latched-messages:

Latched messages
----------------

A publisher with ``transient_local`` durability keeps its last messages and
sends them to subscriptions that connect later.
This is useful for values that rarely change, such as a map or a robot
description.

In a first terminal, publish one message and keep the publisher alive for a
minute:

.. code-block:: console

   $ ros2 topic pub -w 0 --once --keep-alive 60 --qos-durability transient_local /robot_name std_msgs/msg/String 'data: robot1'
   publisher: beginning loop
   publishing #1: std_msgs.msg.String(data='robot1')

In a second terminal, ``echo`` receives the message although it was published
before:

.. code-block:: console

   $ ros2 topic echo /robot_name
   data: robot1
   ---

``echo`` sees that the publisher is ``transient_local`` and subscribes with
the same durability.
Forcing a ``volatile`` subscription receives nothing, because no new message
is published:

.. code-block:: console

   $ ros2 topic echo /robot_name --qos-durability volatile

``ros2 topic info -v`` shows the durability of the publisher:

.. code-block:: console

   $ ros2 topic info /robot_name -v | grep Durability
     Durability: TRANSIENT_LOCAL

Measuring rate, bandwidth and delay
-----------------------------------

In a first terminal, publish a stamped message at 10 Hz.
``header: auto`` fills the header with the current time on every message,
and ``-p 0`` stops ``pub`` from printing every message:

.. code-block:: console

   $ ros2 topic pub -w 0 -r 10 -p 0 /stamped geometry_msgs/msg/PointStamped '{header: auto}'
   publisher: beginning loop

In a second terminal, measure the rate:

.. code-block:: console

   $ ros2 topic hz /stamped
   average rate: 10.001
   	min: 0.100s max: 0.100s std dev: 0.00027s window: 9

the bandwidth:

.. code-block:: console

   $ ros2 topic bw /stamped
   Subscribed to [/stamped]
   463 B/s from 10 messages
   	Message size mean: 44 B min: 44 B max: 44 B

and the delay between the stamp and the reception:

.. code-block:: console

   $ ros2 topic delay /stamped --precision 6
   average delay: 0.000423
   	min: 0.000358s max: 0.000612s std dev: 0.000076s window: 9

``hz`` can also count only some messages.
Here only the messages published in even seconds are counted.
Once a full odd second has been skipped, the rate drops to about half:

.. code-block:: console

   $ ros2 topic hz /stamped --filter 'm.header.stamp.sec % 2 == 0'
   average rate: 9.999
   	min: 0.100s max: 0.100s std dev: 0.00002s window: 2
   average rate: 4.737
   	min: 0.100s max: 1.100s std dev: 0.31423s window: 9
