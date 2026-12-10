Tutorials
=========

Calling a service
-----------------

In a first terminal, start the ``add_two_ints`` server:

.. code-block:: console

   $ ros2 run demo_nodes_cpp add_two_ints_server

In a second terminal, find the service and its type:

.. code-block:: console

   $ ros2 service find example_interfaces/srv/AddTwoInts
   /add_two_ints
   $ ros2 service type /add_two_ints
   example_interfaces/srv/AddTwoInts

Show the fields of the request and the response with ``ros2 interface``:

.. code-block:: console

   $ ros2 interface show example_interfaces/srv/AddTwoInts
   int64 a
   int64 b
   ---
   int64 sum

Call it:

.. code-block:: console

   $ ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts '{a: 2, b: 3}'
   waiting for service to become available...
   requester: making request: example_interfaces.srv.AddTwoInts_Request(a=2, b=3)

   response:
   example_interfaces.srv.AddTwoInts_Response(sum=5)

The server terminal shows the request:

.. code-block:: console

   [INFO] [1796891794.258618013] [add_two_ints_server]: Incoming request
   a: 2 b: 3

Call it twice per second until :kbd:`Ctrl-C`:

.. code-block:: console

   $ ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts '{a: 1}' -r 2

Watching requests and responses
-------------------------------

The ``introspection_service`` and ``introspection_client`` demos call
``/add_two_ints`` twice per second and let you turn introspection on and off
with a parameter.

In a first terminal, start the server:

.. code-block:: console

   $ ros2 run demo_nodes_cpp introspection_service

In a second terminal, start the client:

.. code-block:: console

   $ ros2 run demo_nodes_cpp introspection_client

In a third terminal, try to echo the service.
Introspection is disabled, so there is nothing to show:

.. code-block:: console

   $ ros2 service echo /add_two_ints
   No publishers on topic '/add_two_ints/_service_event'; is service introspection on the client or server enabled?

Stop it with :kbd:`Ctrl-C` and enable introspection with contents on the
server:

.. code-block:: console

   $ ros2 param set /introspection_service service_configure_introspection contents
   Set parameter successful

Now ``echo`` shows when the server receives each request and sends each
response:

.. code-block:: console

   $ ros2 service echo /add_two_ints --flow-style
   info:
     event_type: REQUEST_RECEIVED
     stamp:
       sec: 1796891962
       nanosec: 264140248
     client_gid: [1, 15, 220, 42, 38, 135, 154, 187, 0, 0, 0, 0, 0, 0, 19, 4]
     sequence_number: 228
   request: [{a: 2, b: 3}]
   response: []
   ---
   info:
     event_type: RESPONSE_SENT
     stamp:
       sec: 1796891962
       nanosec: 264249525
     client_gid: [1, 15, 220, 42, 38, 135, 154, 187, 0, 0, 0, 0, 0, 0, 19, 4]
     sequence_number: 228
   request: []
   response: [{sum: 5}]
   ---

With ``metadata`` instead of ``contents``, the events are published without
the request and response:

.. code-block:: console

   $ ros2 param set /introspection_service service_configure_introspection metadata
   Set parameter successful
   $ ros2 service echo /add_two_ints --flow-style
   info:
     event_type: REQUEST_RECEIVED
     stamp:
       sec: 1796891875
       nanosec: 764137077
     client_gid: [1, 15, 220, 42, 38, 135, 154, 187, 0, 0, 0, 0, 0, 0, 19, 4]
     sequence_number: 55
   request: []
   response: []
   ---

The client has its own parameter.
Disable introspection on the server and enable it on the client to see the
``REQUEST_SENT`` and ``RESPONSE_RECEIVED`` events:

.. code-block:: console

   $ ros2 param set /introspection_service service_configure_introspection disabled
   Set parameter successful
   $ ros2 param set /introspection_client client_configure_introspection contents
   Set parameter successful
   $ ros2 service echo /add_two_ints --flow-style
   info:
     event_type: REQUEST_SENT
     ...
   request: [{a: 2, b: 3}]
   response: []
   ---
   info:
     event_type: RESPONSE_RECEIVED
     ...
   request: []
   response: [{sum: 5}]
   ---
