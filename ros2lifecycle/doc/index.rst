ros2lifecycle
=============

``ros2lifecycle`` provides the ``ros2 lifecycle`` command, used to inspect
and change the state of managed (lifecycle) nodes.

.. toctree::
   :maxdepth: 2

   usage
   tutorials
   API reference <modules>

Verbs
-----

.. list-table::
   :header-rows: 1
   :widths: 15 85

   * - Verb
     - Description
   * - ``nodes``
     - List the nodes that have a lifecycle.
   * - ``get``
     - Print the current state of one node, or of all of them.
   * - ``list``
     - List the transitions available from the current state of a node.
   * - ``set``
     - Trigger a transition on a node.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

Lifecycle states
----------------

A managed node goes through four primary states.
Transitions are triggered from outside the node, for example with
``ros2 lifecycle set``.
The numbers are the IDs of the states and of the transitions:

.. image:: images/lifecycle.png
   :alt: unconfigured goes to inactive with configure; inactive goes back to unconfigured with cleanup and to active with activate; active goes back to inactive with deactivate; shutdown goes from any of them to finalized

While a transition runs, the node is in an intermediate state
(``configuring``, ``activating``, ``deactivating``, ``cleaningup``,
``shuttingdown`` or ``errorprocessing``).
If the callback of a transition fails, the node goes back to the state it
started from.

How it works
------------

A managed node offers these services, under its own name
(for example ``/lc_talker/get_state``):

* ``get_state`` (``lifecycle_msgs/srv/GetState``): the current state.
* ``get_available_states`` (``lifecycle_msgs/srv/GetAvailableStates``): all
  the states of the node.
* ``get_available_transitions`` and ``get_transition_graph``
  (``lifecycle_msgs/srv/GetAvailableTransitions``): the transitions
  available from the current state, and all the transitions.
* ``change_state`` (``lifecycle_msgs/srv/ChangeState``): trigger a
  transition.

``ros2 lifecycle`` finds the managed nodes in the ROS graph, through the
``ros2`` daemon, by looking for nodes with a ``get_state`` service, and then
calls ``get_state``, ``get_available_transitions``,
``get_transition_graph`` and ``change_state``.
The node also publishes each state change on its ``transition_event`` topic.
