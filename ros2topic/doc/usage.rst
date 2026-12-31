Usage
=====

The examples on this page use the ``talker`` and ``listener`` demo nodes.
Start each one in its own terminal:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker

.. code-block:: console

   $ ros2 run demo_nodes_py listener

Run ``ros2 topic <verb> --help`` for the full list of options of each verb.

list
----

List the topics in the graph.

.. code-block:: console

   $ ros2 topic list
   /chatter
   /parameter_events
   /rosout

``-t`` / ``--show-types``
   Show the type of each topic.

   .. code-block:: console

      $ ros2 topic list -t
      /chatter [example_interfaces/msg/String]
      /parameter_events [rcl_interfaces/msg/ParameterEvent]
      /rosout [rcl_interfaces/msg/Log]

``-c`` / ``--count-topics``
   Only print the number of topics.

``-v`` / ``--verbose``
   Group the topics by publishers and subscriptions, with their counts.

   .. code-block:: console

      $ ros2 topic list -v
      Published topics:
       * /chatter [example_interfaces/msg/String] 1 publisher
       * /parameter_events [rcl_interfaces/msg/ParameterEvent] 3 publishers
       * /rosout [rcl_interfaces/msg/Log] 3 publishers

      Subscribed topics:
       * /chatter [example_interfaces/msg/String] 1 subscriber

``--include-hidden-topics``
   Also list hidden topics.

info
----

Show the type of a topic and how many publishers and subscriptions it has.

.. code-block:: console

   $ ros2 topic info /chatter
   Type: example_interfaces/msg/String
   Publisher count: 1
   Subscription count: 1

``-v`` / ``--verbose`` adds the node, GID and QoS profile of every publisher
and subscription.
This is useful to find QoS incompatibilities:

.. code-block:: console

   $ ros2 topic info /chatter -v
   Type: example_interfaces/msg/String

   Publisher count: 1

   Node name: talker
   Node namespace: /
   Topic type: example_interfaces/msg/String
   Topic type hash: RIHS01_5509d866a579951f2fc6c19577c32605ba16f308cae7b498341d79536d4eb06b
   Endpoint type: PUBLISHER
   GID: 01.0f.d3.8f.cb.96.8a.d7.00.00.00.00.00.00.13.03
   QoS profile:
     Reliability: RELIABLE
     History (Depth): KEEP_LAST (7)
     Durability: VOLATILE
     Lifespan: Infinite
     Deadline: Infinite
     Liveliness: AUTOMATIC
     Liveliness lease duration: Infinite

   Subscription count: 1

   Node name: listener
   ...

An unknown topic is reported as an error:

.. code-block:: console

   $ ros2 topic info /nope
   Unknown topic '/nope'

type
----

Print the type of a topic.

.. code-block:: console

   $ ros2 topic type /chatter
   example_interfaces/msg/String

find
----

List the topics of a given type.
The type must be given in its full form (``package/msg/Type``).

.. code-block:: console

   $ ros2 topic find example_interfaces/msg/String
   /chatter

``-c`` / ``--count-topics`` only prints the number of topics, and
``--include-hidden-topics`` includes hidden topics.

echo
----

Print the messages received on a topic, in YAML.
Stop it with :kbd:`Ctrl-C`.

.. code-block:: console

   $ ros2 topic echo /chatter
   data: 'Hello World: 15'
   ---
   data: 'Hello World: 16'
   ---

The message type is found from the graph.
It can also be given after the topic name, which is needed when the topic
is not published yet:

.. code-block:: console

   $ ros2 topic echo /chatter example_interfaces/msg/String

Stopping
^^^^^^^^

``--once``
   Print the first message and exit.

``--timeout N``
   Exit after ``N`` seconds.

Selecting what is printed
^^^^^^^^^^^^^^^^^^^^^^^^^

``--field FIELD``
   Print only one field.
   Use ``.`` for sub-fields and ``.[N]`` for an element of an array.
   It can be given several times.

   .. code-block:: console

      $ ros2 topic echo /chatter --once --field data
      Hello World: 19
      ---
      $ ros2 topic echo /stamped --once --field header.stamp --field point.x
      sec: 1796856746
      nanosec: 497755591
      0.0
      ---
      $ ros2 topic echo /arr --once --field 'data.[1]'
      20
      ---

``--filter EXPR``
   Only print the messages for which the Python expression ``EXPR`` is
   true.
   The message is available as ``m``.
   Only a restricted subset of Python is supported: attributes must be message
   fields, and only common builtins and string methods can be called.

   .. code-block:: console

      $ ros2 topic echo /chatter --once --filter 'm.data.endswith("0")'
      data: 'Hello World: 30'
      ---

``--no-arr`` / ``--no-str``
   Replace arrays / strings with a short description.

   .. code-block:: console

      $ ros2 topic echo /chatter --once --no-str
      data: '<string length: <15>>'
      ---

``--truncate-length N`` / ``-l N``
   Truncate arrays, bytes and strings longer than ``N`` (default ``128``).
   ``--full-length`` / ``-f`` never truncates.

   .. code-block:: console

      $ ros2 topic echo /chatter --once -l 5
      data: Hello...
      ---

Output format
^^^^^^^^^^^^^

``--csv``
   Print each message as one line of comma separated values.

   .. code-block:: console

      $ ros2 topic echo /arr --once --csv
      0,10,20,30

``--flow-style``
   Print YAML collections inline.

   .. code-block:: console

      $ ros2 topic echo /chatter --once --flow-style
      {data: 'Hello World: 27'}
      ---

``--raw``
   Print the serialized bytes of the message.

   .. code-block:: console

      $ ros2 topic echo /chatter --once --raw
      b'\x00\x01\x00\x00\x10\x00\x00\x00Hello World: 24\x00'
      ---

``-i`` / ``--include-message-info``
   Also print the message info (timestamps, sequence numbers and publisher
   GID).

   .. code-block:: console

      $ ros2 topic echo /chatter --once -i
      publication_sequence_number: 22
      publisher_gid:
        data: !!binary |
          AQ/Tj8uWitcAAAAAAAATAw==
        implementation_identifier: rmw_fastrtps_cpp
      received_timestamp: 1796856231286394613
      reception_sequence_number: null
      source_timestamp: 1796856231286267562
      ---
      data: 'Hello World: 22'
      ---

``-c`` / ``--clear``
   Clear the terminal before each message.

Other options
^^^^^^^^^^^^^

``-n NAME`` / ``--node-name NAME``
   Name of the node created by ``echo`` (hidden by default).

``--no-lost-messages``
   Do not print a notice when the middleware reports lost messages.

The QoS options are described in :doc:`index`.

pub
---

Publish a message to a topic.
The values are given in YAML; fields that are not set keep their default
value.

.. code-block:: console

   $ ros2 topic pub /test std_msgs/msg/String 'data: hi'
   publisher: beginning loop
   publishing #1: std_msgs.msg.String(data='hi')

   publishing #2: std_msgs.msg.String(data='hi')

By default ``pub`` publishes once per second until :kbd:`Ctrl-C`.

How many messages
^^^^^^^^^^^^^^^^^

``-r N`` / ``--rate N``
   Publish at ``N`` Hz (default ``1``).

``-1`` / ``--once``
   Publish one message and exit.

``-t N`` / ``--times N``
   Publish ``N`` messages and exit.

``-p N`` / ``--print N``
   Only print every ``N``-th message; ``0`` prints none.

``--keep-alive N``
   Seconds to keep the node alive after the last message (default ``0.1``).

Waiting for subscriptions
^^^^^^^^^^^^^^^^^^^^^^^^^

With ``--once`` and ``--times``, ``pub`` waits for one matching subscription
before publishing, so the message is not lost:

.. code-block:: console

   $ ros2 topic pub --once /test std_msgs/msg/String 'data: hi'
   Waiting for at least 1 matching subscription(s)...
   Waiting for at least 1 matching subscription(s)...

``-w N`` / ``--wait-matching-subscriptions N``
   Wait for ``N`` subscriptions; ``-w 0`` does not wait.

``--max-wait-time-secs N``
   Give up after ``N`` seconds:

   .. code-block:: console

      $ ros2 topic pub -1 --max-wait-time-secs 1 /nobody std_msgs/msg/String
      Waiting for at least 1 matching subscription(s)...
      Waiting for at least 1 matching subscription(s)...
      Timed out waiting for subscribers: Expected 1 subscriber but only got 0 subscribers

A subscription only matches if it uses the same message type and a
compatible QoS.

Message values
^^^^^^^^^^^^^^

Values are given as a YAML dictionary:

.. code-block:: console

   $ ros2 topic pub -1 /point geometry_msgs/msg/Point '{x: 1.0, y: 2.0}'

Two placeholders fill timestamps with the current time:

``now``
   For a ``builtin_interfaces/msg/Time`` field.

``auto``
   For a ``std_msgs/msg/Header`` field; sets the stamp to now and leaves
   ``frame_id`` empty.

.. code-block:: console

   $ ros2 topic pub -1 -w 0 /stamped geometry_msgs/msg/PointStamped '{header: auto, point: {x: 1.0}}'
   publisher: beginning loop
   publishing #1: geometry_msgs.msg.PointStamped(header=std_msgs.msg.Header(stamp=builtin_interfaces.msg.Time(sec=1796856413, nanosec=565823599), frame_id=''), point=geometry_msgs.msg.Point(x=1.0, y=0.0, z=0.0))

   $ ros2 topic pub -1 -w 0 /stamped geometry_msgs/msg/PointStamped '{header: {stamp: now, frame_id: map}}'

The stamp is updated for every published message.

``--yaml-file FILE``
   Read the messages from a YAML file with one document per message
   (separated by ``---``), such as the output of ``ros2 topic echo``.
   ``pub`` publishes the documents in order, at ``--rate``, and stops after
   the last one.

   .. code-block:: console

      $ cat msgs.yaml
      data: one
      ---
      data: two
      ---
      data: three
      $ ros2 topic pub -w 0 -r 10 /test std_msgs/msg/String --yaml-file msgs.yaml
      publisher: beginning loop
      publishing #1: std_msgs.msg.String(data='one')

      publishing #2: std_msgs.msg.String(data='two')

      publishing #3: std_msgs.msg.String(data='three')

``--stdin``
   Read the values from standard input.

Invalid values are reported:

.. code-block:: console

   $ ros2 topic pub -1 -w 0 /test std_msgs/msg/String 'bad'
   The passed value needs to be a dictionary in YAML format
   $ ros2 topic pub -1 -w 0 /test std_msgs/msg/String '{foo: 1}'
   Failed to populate field: 'String' object has no attribute 'foo'

``-n NAME`` / ``--node-name NAME`` sets the name of the publishing node.

hz
--

Print the rate at which messages are received.
Stop it with :kbd:`Ctrl-C`.

.. code-block:: console

   $ ros2 topic hz /stamped
   average rate: 10.001
   	min: 0.100s max: 0.100s std dev: 0.00027s window: 9
   average rate: 10.000
   	min: 0.100s max: 0.100s std dev: 0.00023s window: 19

Several topics are shown as a table:

.. code-block:: console

   $ ros2 topic hz /chatter /stamped
   Subscribed to [/chatter]
   Subscribed to [/stamped]
    topic      rate   min_delta   max_delta   std_dev   window
   ===========================================================
   /chatter   1.000   1.000       1.000       0.00000   1
   /stamped   9.999   0.100       0.100       0.00013   19

``hz`` waits until each topic is published, in the given order, before
subscribing to the next one.

``-a`` / ``--all``
   Measure all the topics.

``-w N`` / ``--window N``
   Number of messages used to compute the statistics (default ``10000``).

``--filter EXPR``
   Only count the messages for which the Python expression ``EXPR`` is true
   (the message is ``m``).
   The same restrictions as for ``ros2 topic echo --filter`` apply.

``--wall-time``
   Use the wall clock, for example when ``/clock`` is not published in
   simulation.

``--acceptable-buffer-backends BACKENDS``
   Comma separated list of buffer backends to accept, for messages that
   use non-CPU buffers.

bw
--

Print the bandwidth used by one or more topics.

.. code-block:: console

   $ ros2 topic bw /chatter
   Subscribed to [/chatter]
   44 B/s from 2 messages
   	Message size mean: 24 B min: 24 B max: 24 B

   $ ros2 topic bw /chatter /stamped
   Subscribed to [/chatter]
   Subscribed to [/stamped]
    topic     bandwidth   window   mean   min    max
   ==================================================
   /chatter   44 B/s      2        24 B   24 B   24 B
   /stamped   449 B/s     20       44 B   44 B   44 B

``bw`` accepts ``-a`` / ``--all`` and ``-w N`` / ``--window N``
(default ``100``) like ``hz``.

delay
-----

Print the delay between the ``header.stamp`` of each message and the time
it is received.
The message must have a ``header``:

.. code-block:: console

   $ ros2 topic delay /stamped
   average delay: 0.000
   	min: 0.000s max: 0.001s std dev: 0.00005s window: 9

   $ ros2 topic delay /chatter
   msg does not have header

``--precision N``
   Number of decimals (``0`` to ``9``, default ``3``).

   .. code-block:: console

      $ ros2 topic delay /stamped --precision 6
      average delay: 0.000423
      	min: 0.000358s max: 0.000612s std dev: 0.000076s window: 9

``-w N`` / ``--window N``
   Number of messages used to compute the statistics (default ``10000``).
