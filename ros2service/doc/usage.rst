Usage
=====

The examples on this page use the ``add_two_ints_server`` demo node.
Start it in its own terminal:

.. code-block:: console

   $ ros2 run demo_nodes_cpp add_two_ints_server

Run ``ros2 service <verb> --help`` for the full list of options of each verb.

list
----

List the services in the graph.
Every node also offers parameter and type description services:

.. code-block:: console

   $ ros2 service list
   /add_two_ints
   /add_two_ints_server/describe_parameters
   /add_two_ints_server/get_parameter_types
   /add_two_ints_server/get_parameters
   /add_two_ints_server/get_type_description
   /add_two_ints_server/list_parameters
   /add_two_ints_server/set_parameters
   /add_two_ints_server/set_parameters_atomically

``-t`` / ``--show-types``
   Show the type of each service.

   .. code-block:: console

      $ ros2 service list -t
      /add_two_ints [example_interfaces/srv/AddTwoInts]
      /add_two_ints_server/describe_parameters [rcl_interfaces/srv/DescribeParameters]
      /add_two_ints_server/get_parameter_types [rcl_interfaces/srv/GetParameterTypes]
      ...

``-c`` / ``--count-services``
   Only print the number of services.

``--include-hidden-services``
   Also list hidden services.

info
----

Show the type of a service and how many clients and servers it has:

.. code-block:: console

   $ ros2 service info /add_two_ints
   Type: example_interfaces/srv/AddTwoInts
   Clients count: 0
   Services count: 1

``-v`` / ``--verbose`` adds the node, GIDs and QoS profiles of every client
and server:

.. code-block:: console

   $ ros2 service info /add_two_ints -v
   Type: example_interfaces/srv/AddTwoInts
   Clients count: 0
   Services count: 1
   Node name: add_two_ints_server
   Node namespace: /
   Service type: example_interfaces/srv/AddTwoInts
   Service type hash: RIHS01_e118de6bf5eeb66a2491b5bda11202e7b68f198d6f67922cf30364858239c81a
   Endpoint type: SERVER
   Endpoint count: 2
   GIDs:
    - Request Reader : 01.0f.dc.2a.d8.81.00.e0.00.00.00.00.00.00.13.04
    - Response Writer : 01.0f.dc.2a.d8.81.00.e0.00.00.00.00.00.00.14.03
   QoS profiles:
    - Request Reader :
         Reliability: RELIABLE
         History (Depth): KEEP_LAST (10)
         Durability: VOLATILE
         Lifespan: Infinite
         Deadline: Infinite
         Liveliness: AUTOMATIC
         Liveliness lease duration: Infinite
    - Response Writer :
         ...

An unknown service is reported as an error:

.. code-block:: console

   $ ros2 service info /nope
   Unknown service '/nope'

type
----

Print the type of a service:

.. code-block:: console

   $ ros2 service type /add_two_ints
   example_interfaces/srv/AddTwoInts

For an unknown service it prints nothing and exits with code ``1``.

find
----

List the services of a given type.
The type must be given in its full form (``package/srv/Type``):

.. code-block:: console

   $ ros2 service find example_interfaces/srv/AddTwoInts
   /add_two_ints

``-c`` / ``--count-services`` only prints the number of services, and
``--include-hidden-services`` includes hidden services.

call
----

Call a service with a request given in YAML and print the response:

.. code-block:: console

   $ ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts '{a: 2, b: 3}'
   waiting for service to become available...
   requester: making request: example_interfaces.srv.AddTwoInts_Request(a=2, b=3)

   response:
   example_interfaces.srv.AddTwoInts_Response(sum=5)

Fields that are not given keep their default value; without values, the
request is sent with all the default values:

.. code-block:: console

   $ ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts
   waiting for service to become available...
   requester: making request: example_interfaces.srv.AddTwoInts_Request(a=0, b=0)

   response:
   example_interfaces.srv.AddTwoInts_Response(sum=0)

The ``now`` and ``auto`` placeholders fill ``builtin_interfaces/msg/Time``
and ``std_msgs/msg/Header`` fields with the current time, as in
``ros2 topic pub``.

``call`` waits until a server with the same type is available.
With a wrong service type it keeps waiting.

``-r N`` / ``--rate N``
   Repeat the call ``N`` times per second until :kbd:`Ctrl-C`.

``--timeout N``
   Fail if the response does not arrive within ``N`` seconds.
   It does not limit the wait for the service to become available.

``--stdin``
   Read the request values from standard input:

   .. code-block:: console

      $ echo '{a: 5, b: 6}' | ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts --stdin
      waiting for service to become available...
      requester: making request: example_interfaces.srv.AddTwoInts_Request(a=5, b=6)

      response:
      example_interfaces.srv.AddTwoInts_Response(sum=11)

Invalid fields are reported:

.. code-block:: console

   $ ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts '{c: 1}'
   Failed to populate field: 'AddTwoInts_Request' object has no attribute 'c'

echo
----

Print the requests and responses of a service.
``echo`` uses `service introspection
<https://docs.ros.org/en/rolling/Developer-Tools/Introspection-and-analysis/Service-Introspection.html>`_:
the client or the server must publish its events on
``<service name>/_service_event``.
Introspection is disabled by default; see :doc:`tutorials` for how to enable
it.

.. image:: images/introspection.png
   :alt: clients and servers publish events to /add_two_ints/_service_event, which ros2 service echo prints

If nobody publishes the events, ``echo`` says so and keeps waiting:

.. code-block:: console

   $ ros2 service echo /add_two_ints
   No publishers on topic '/add_two_ints/_service_event'; is service introspection on the client or server enabled?

Each event shows its type (``REQUEST_SENT``, ``REQUEST_RECEIVED``,
``RESPONSE_SENT`` or ``RESPONSE_RECEIVED``), the client GID, the sequence
number, and the request or response when the introspection mode is
``contents``.

The type of the service is found from the graph; it can also be given after
the service name.

``--flow-style``
   Print the lists, such as the client GID, inline.

``--csv``
   Print each event as one line of comma separated values.

``--no-arr`` / ``--no-str`` / ``--truncate-length N`` / ``--full-length``
   Same as in ``ros2 topic echo``.
