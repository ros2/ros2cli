ros2multicast
=============

``ros2multicast`` provides the ``ros2 multicast`` command, used to check that
UDP multicast packets pass between two hosts.
ROS 2 discovery uses UDP multicast by default, so when nodes on two hosts do
not see each other, this is one of the first things to check.

.. toctree::
   :maxdepth: 2

   usage
   tutorials
   API reference <modules>

Verbs
-----

``receive``
   Join a multicast group, wait for one datagram, print it and exit.

``send``
   Send one datagram with the text ``Hello World!`` to a multicast group.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

How it works
------------

.. image:: images/multicast.png
   :alt: receive on robot2 joins the multicast group 225.0.0.1 and listens on port 49150; send on robot1 sends one datagram to the group through the network, where each router lowers the TTL by 1; receive prints the first datagram and exits

1. ``receive`` joins the multicast group, ``225.0.0.1`` by default, and
   listens on the UDP port, ``49150`` by default.
   It waits until a datagram arrives; there is no timeout.
2. ``send`` sends one datagram with the text ``Hello World!`` to the same
   group and port.
3. ``receive`` prints the text and the address of the sender, and exits.

If the text arrives, multicast works between the two hosts for that group
and port.
If it does not, something between them drops it: a firewall, a router, or a
Wi-Fi access point that filters multicast.

``send`` and ``receive`` do not use ROS: they do not start a node and they
work the same with every RMW implementation and ``ROS_DOMAIN_ID``.

On the same host
----------------

A datagram sent to a group also reaches the receivers of that group on the
same host.
Running both verbs on one host only checks the local setup, such as the
firewall of that host.
To check the network, run them on two hosts.

Relation with ``ros2 doctor hello``
-----------------------------------

``ros2 doctor hello`` sends and receives multicast datagrams on the same
default group and port, and also checks a ROS topic.
While it runs on a host, ``ros2 multicast receive`` prints one of its
datagrams:

.. code-block:: console

   $ ros2 multicast receive
   Waiting for UDP multicast datagram...
   Received from 192.168.1.10:54012: 'hello, it's me robot1'
