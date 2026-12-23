ros2service
===========

``ros2service`` provides the ``ros2 service`` command, used to inspect, call
and monitor ROS services from the command line.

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
     - List the services in the graph.
   * - ``info``
     - Show the type of a service and how many clients and servers it has.
   * - ``type``
     - Print the type of a service.
   * - ``find``
     - List the services of a given type.
   * - ``call``
     - Call a service and print the response.
   * - ``echo``
     - Print the requests and responses of a service, using service
       introspection.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

Common options
--------------

``list``, ``info``, ``type`` and ``find`` get the graph from the ``ros2``
daemon, and so does ``echo`` when the service type is not given.
``list`` and ``info`` accept the common ``--no-daemon``, ``--spin-time`` and
``--use-sim-time`` options (see the ``ros2cli`` documentation).

Hidden services
^^^^^^^^^^^^^^^

Services with a name part starting with ``_`` (for example ``/_hidden_add``)
are hidden.

* ``list``, ``find``, ``info`` and ``type`` only show them with
  ``--include-hidden-services``.
  For ``list`` and ``find`` the option can go before or after the verb; for
  ``info`` and ``type`` it goes before the verb:

  .. code-block:: console

     $ ros2 service list --include-hidden-services
     $ ros2 service --include-hidden-services info /_hidden_add

* ``call`` and ``echo`` work with hidden services without any option.

Quality of service options
^^^^^^^^^^^^^^^^^^^^^^^^^^

``call`` and ``echo`` accept ``--qos-profile`` (default
``services_default``) and the ``--qos-depth``, ``--qos-history``,
``--qos-reliability``, ``--qos-durability``, ``--qos-liveliness`` and
``--qos-liveliness-lease-duration-seconds`` options to override one policy of
the profile.
For ``call`` they apply to the service client; for ``echo`` to the
subscription to the service events.
