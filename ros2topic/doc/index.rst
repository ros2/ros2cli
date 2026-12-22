ros2topic
=========

``ros2topic`` provides the ``ros2 topic`` command, used to inspect, monitor
and publish to ROS topics from the command line.

.. toctree::
   :maxdepth: 2

   usage
   tutorials
   API reference <modules>

Verbs
-----

.. image:: images/verbs.png
   :alt: ros2 topic pub publishes to a topic; echo, hz, bw and delay subscribe to it; list, info, type and find query the graph

.. list-table::
   :header-rows: 1
   :widths: 15 85

   * - Verb
     - Description
   * - ``list``
     - List the topics in the graph.
   * - ``info``
     - Show the type of a topic and its publishers and subscriptions.
   * - ``type``
     - Print the type of a topic.
   * - ``find``
     - List the topics of a given type.
   * - ``echo``
     - Print the messages published on a topic.
   * - ``pub``
     - Publish messages to a topic.
   * - ``hz``
     - Measure the publishing rate of one or more topics.
   * - ``bw``
     - Measure the bandwidth used by one or more topics.
   * - ``delay``
     - Measure the delay between the ``header.stamp`` of a message and the
       time it is received.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

Common options
--------------

Query options
^^^^^^^^^^^^^

``list``, ``info``, ``type``, ``find`` and ``echo`` get the graph from the
``ros2`` daemon and accept the common ``--no-daemon``, ``--spin-time`` and
``--use-sim-time`` options (see the ``ros2cli`` documentation).
``pub``, ``hz``, ``bw`` and ``delay`` always create their own node; they accept
``--spin-time`` and ``--use-sim-time``.

Hidden topics
^^^^^^^^^^^^^

Topics with a name part starting with ``_`` (for example ``/_hidden``) are
hidden.
``list`` and ``find`` only show them with ``--include-hidden-topics``:

.. code-block:: console

   $ ros2 topic list --include-hidden-topics

``info`` and ``echo`` work with hidden topics without any option.

Quality of service options
^^^^^^^^^^^^^^^^^^^^^^^^^^

``echo``, ``pub``, ``hz``, ``bw`` and ``delay`` accept the same QoS options:

``--qos-profile``
   Preset profile, for example ``default``, ``sensor_data`` or
   ``system_default``.
   Subscribing verbs use ``sensor_data`` and ``pub`` uses ``default``.

``--qos-depth``, ``--qos-history``, ``--qos-reliability``, ``--qos-durability``, ``--qos-liveliness``, ``--qos-liveliness-lease-duration-seconds``
   Override one policy of the profile.

Unless one of the policy overrides is given, the subscribing verbs (``echo``,
``hz``, ``bw`` and ``delay``) start from the ``--qos-profile`` profile and
adapt its reliability and durability to the publishers of the topic:

* If all publishers are ``reliable``, they subscribe as ``reliable``;
  otherwise as ``best_effort``.
* If all publishers are ``transient_local``, they subscribe as
  ``transient_local`` and receive the last published messages
  (see :ref:`latched-messages`); otherwise as ``volatile``.

When any policy override (``--qos-depth``, ``--qos-history``,
``--qos-reliability``, ``--qos-durability``, ``--qos-liveliness`` or
``--qos-liveliness-lease-duration-seconds``) is given, the profile is used with
the overrides applied, without looking at the publishers.
``--qos-profile`` alone does not turn off the adaptation.
For example, ``ros2 topic echo /robot_name --qos-profile default`` still
receives a latched message, although ``default`` is ``volatile``.

Interactive selection
^^^^^^^^^^^^^^^^^^^^^

``echo``, ``info``, ``type``, ``hz`` and ``bw`` can be run without a topic
name in an interactive terminal.
They then show the list of topics in `fzf <https://github.com/junegunn/fzf>`_
to choose one.
