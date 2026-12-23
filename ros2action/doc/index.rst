ros2action
==========

``ros2action`` provides the ``ros2 action`` command, used to inspect the
actions of a running ROS system, send goals to action servers and watch what
happens on an action.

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
   * - ``list``
     - List the actions in the ROS graph.
   * - ``info``
     - Show the action clients and servers of an action.
   * - ``type``
     - Print the type of an action.
   * - ``find``
     - List the actions of a given type.
   * - ``send_goal``
     - Send a goal to an action server and wait for the result.
   * - ``echo``
     - Print the goals, results, cancellations, feedback and status of an
       action.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

How it works
------------

An action is built on three services and two topics, all under
``<action name>/_action/``:

.. image:: images/action.png
   :alt: send_goal calls the send_goal and get_result services of the action, calls cancel_goal on Ctrl-C and subscribes to the feedback topic with --feedback; echo subscribes to the feedback and status topics and to the service events of the three services

* ``send_goal`` creates an action client. It sends the goal with the
  ``send_goal`` service, waits for the result with the ``get_result``
  service and, with ``--feedback``, prints the ``feedback`` topic.
  ``Ctrl-C`` cancels the goal with the ``cancel_goal`` service.
* ``echo`` subscribes to the ``feedback`` and ``status`` topics and to the
  service events of the three services.
  The service events are only published when service introspection is
  enabled on the action server or client (see :doc:`tutorials`).
* ``list``, ``info``, ``type`` and ``find`` only read the ROS graph,
  through the ``ros2`` daemon.

Action names and types
----------------------

Action names can be given with or without the leading ``/``
(``ros2 action info fibonacci`` is the same as
``ros2 action info /fibonacci``).
Action types are written ``<package>/action/<Name>``, for example
``example_interfaces/action/Fibonacci``.
Use ``ros2 interface show <type>`` to see the goal, result and feedback
fields of a type.
