Tutorials
=========

Checking multicast between two hosts
------------------------------------

This tutorial checks that the multicast datagrams of one host reach another
one, robot1 and robot2 on the same network.

First, check each host on its own.
On robot2, in a first terminal, wait for a datagram:

.. code-block:: console

   $ ros2 multicast receive
   Waiting for UDP multicast datagram...

In a second terminal of robot2, send one:

.. code-block:: console

   $ ros2 multicast send
   Sending one UDP multicast datagram...

The first terminal prints it and exits:

.. code-block:: console

   Received from 192.168.1.11:56504: 'Hello World!'

The datagram did not leave robot2, so this only shows that its firewall lets
it in.
Do the same on robot1.

Now check the network.
On robot2, wait for a datagram again:

.. code-block:: console

   $ ros2 multicast receive
   Waiting for UDP multicast datagram...

On robot1, send one:

.. code-block:: console

   $ ros2 multicast send
   Sending one UDP multicast datagram...

On robot2, the sender is now robot1, ``192.168.1.10``:

.. code-block:: console

   Received from 192.168.1.10:42377: 'Hello World!'

Repeat it the other way round, with ``receive`` on robot1 and ``send`` on
robot2: multicast can work in one direction and not in the other.

If ``receive`` keeps waiting, stop it with :kbd:`Ctrl-C` and check:

* the firewall of the receiving host, which may drop UDP datagrams to the
  port;
* that both hosts are on the same network, or that ``--ttl`` is high enough
  to cross the routers between them;
* the Wi-Fi access point or switch, which may filter multicast.

Checking the multicast address of ROS 2 discovery
-------------------------------------------------

The default group and port of ``ros2 multicast`` are not the ones ROS 2
uses.
With Fast DDS and Cyclone DDS, the nodes find each other by sending
datagrams to the group ``239.255.0.1``, on port ``7400 + 250 × domain ID``:
``7400`` for ``ROS_DOMAIN_ID=0``, ``7650`` for ``ROS_DOMAIN_ID=1``, and so on.
A firewall can let one port in and drop another one, so this tutorial checks
the group and port of domain 1.

Stop the ROS nodes of domain 1 on both hosts first.
Otherwise the first datagram that arrives is a discovery datagram of one of
them, printed as bytes that start with ``b'RTPS``, not the ``Hello World!``
sent by the tutorial.

On robot2, wait for a datagram on that group and port:

.. code-block:: console

   $ ros2 multicast receive --group 239.255.0.1 --port 7650
   Waiting for UDP multicast datagram...

On robot1, send one:

.. code-block:: console

   $ ros2 multicast send --group 239.255.0.1 --port 7650
   Sending one UDP multicast datagram...

On robot2:

.. code-block:: console

   Received from 192.168.1.10:42102: 'Hello World!'

If it arrives, the discovery datagrams of domain 1 reach robot2.
To check that the nodes of both hosts can also talk over a ROS topic, use
``ros2 doctor hello``.
