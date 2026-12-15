Usage
=====

Both verbs need the same group and port to talk to each other.
Start ``receive`` first: a datagram sent while nobody listens is lost.

receive
-------

Wait for one datagram on the default group and port:

.. code-block:: console

   $ ros2 multicast receive
   Waiting for UDP multicast datagram...

When it arrives, ``receive`` prints the address and port of the sender and
the text, and exits:

.. code-block:: console

   Received from 192.168.1.10:56504: 'Hello World!'

The port in the output is the port the sender used, not the port of the
group.
A datagram that is not UTF-8 text, such as a discovery datagram of a ROS
node, is printed as bytes:

.. code-block:: console

   Received from 192.168.1.10:41025: b'RTPS\x02\x05\x01\x10\x01\x10\xc2\xfe...'

``receive`` waits until a datagram arrives; stop it with :kbd:`Ctrl-C`.

``--group GROUP``
   The multicast group to join.
   The default is ``225.0.0.1``.

``--port PORT``
   The UDP port to listen on.
   The default is ``49150``.
   Ports below 1024 need root privileges.

send
----

Send one datagram with the text ``Hello World!`` to the default group and
port:

.. code-block:: console

   $ ros2 multicast send
   Sending one UDP multicast datagram...

``send`` does not know if anybody received it: check the output of
``receive``.

``--group GROUP``
   The multicast group to send to.
   The default is ``225.0.0.1``.

``--port PORT``
   The UDP port to send to.
   The default is ``49150``.

``--ttl TTL``
   The time to live of the datagram: the number of routers it can cross.
   Every router lowers it by 1 and drops the datagram when it reaches 0.
   When it is not given, the system default is used, which is ``1`` on Linux:
   the datagram stays in the local network.
   Use a higher value to check a multicast route between networks:

   .. code-block:: console

      $ ros2 multicast send --ttl 3
      Sending one UDP multicast datagram...

Another group and port
----------------------

Use the same ``--group`` and ``--port`` on both hosts.
On robot2:

.. code-block:: console

   $ ros2 multicast receive --group 239.1.2.3 --port 50000
   Waiting for UDP multicast datagram...

On robot1:

.. code-block:: console

   $ ros2 multicast send --group 239.1.2.3 --port 50000
   Sending one UDP multicast datagram...

On robot2:

.. code-block:: console

   Received from 192.168.1.10:51223: 'Hello World!'

Multicast groups go from ``224.0.0.0`` to ``239.255.255.255``.
With a different group or port, ``receive`` does not get the datagram and
keeps waiting.

Invalid values
--------------

``--port`` and ``--ttl`` must be positive integers:

.. code-block:: console

   $ ros2 multicast send --port 0
   usage: ros2 multicast send [-h] [--group GROUP] [--port PORT] [--ttl TTL]
   ros2 multicast send: error: argument --port: value must be a positive integer

   $ ros2 multicast send --ttl abc
   usage: ros2 multicast send [-h] [--group GROUP] [--port PORT] [--ttl TTL]
   ros2 multicast send: error: argument --ttl: value must be a positive integer
