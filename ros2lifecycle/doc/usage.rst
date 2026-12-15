Usage
=====

The examples on this page use the lifecycle talker of the ``lifecycle``
demo package, started in its own terminal:

.. code-block:: console

   $ ros2 run lifecycle lifecycle_talker

nodes
-----

List the nodes that have a lifecycle:

.. code-block:: console

   $ ros2 lifecycle nodes
   /lc_talker

``-a``, ``--all``, ``--include-hidden-nodes``
   Also list the hidden nodes.

``-c``, ``--count-nodes``, ``--count``
   Only print the number of nodes.

   .. code-block:: console

      $ ros2 lifecycle nodes -c
      1

get
---

Print the current state of a node, with its ID:

.. code-block:: console

   $ ros2 lifecycle get /lc_talker
   unconfigured [1]

``node_name``
   The node, with or without the leading ``/``.
   Without it, the state of every managed node is printed, after its name:

   .. code-block:: console

      $ ros2 lifecycle get
      /lc_talker: unconfigured [1]

list
----

List the transitions available from the current state of a node, with their
IDs and the states they go from and to:

.. code-block:: console

   $ ros2 lifecycle list /lc_talker
   - configure [1]
           Start: unconfigured
           Goal: configuring
   - shutdown [5]
           Start: unconfigured
           Goal: shuttingdown

The goal is the intermediate state of the transition.

``-a``, ``--all``
   List all the transitions of the node, from any state, including those
   that end the intermediate states (``transition_success``,
   ``transition_failure``, ``transition_error``, ...).

   .. code-block:: console

      $ ros2 lifecycle list /lc_talker -a
      - configure [1]
              Start: unconfigured
              Goal: configuring
      - transition_success [10]
              Start: configuring
              Goal: inactive
      - transition_failure [11]
              Start: configuring
              Goal: unconfigured
      ...

set
---

Trigger a transition, by label or by ID:

.. code-block:: console

   $ ros2 lifecycle set /lc_talker configure
   Transitioning successful

   $ ros2 lifecycle set /lc_talker 3
   Transitioning successful

   $ ros2 lifecycle get /lc_talker
   active [3]

``transition``
   The label or the ID of a transition available from the current state,
   as listed by ``ros2 lifecycle list``.
   Any other transition is reported, with the available ones:

   .. code-block:: console

      $ ros2 lifecycle set /lc_talker configure
      Unknown transition requested, available ones are:
      - deactivate [4]
      - shutdown [7]

When the callback of the transition fails in the node, ``set`` prints
``Transitioning failed`` on the standard error and exits with 1, and the
node stays in its state.

Common options
--------------

``--include-hidden-nodes``
   For ``get``, ``list`` and ``set``: also consider the hidden nodes.

``--timeout N``
   For ``get``, ``list`` and ``set``: how long to wait for the services of
   the node to be available and to answer, in seconds (by default, wait
   forever).
   A node that does not answer in time is reported:

   .. code-block:: console

      $ ros2 lifecycle get /lc_talker --timeout 2
      Timed out waiting for get_state service (timeout: 2.0s)

``--no-daemon``, ``--spin-time SPIN_TIME``, ``-s``, ``--use-sim-time``
   The usual options to find the nodes (see the ``ros2cli``
   documentation).

An unknown node is reported as an error:

.. code-block:: console

   $ ros2 lifecycle get /nope
   Node '/nope' not found
