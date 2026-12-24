Usage
=====

The examples on this page load the components of the ``composition`` package
into a container started in its own terminal:

.. code-block:: console

   $ ros2 run rclcpp_components component_container

The container uses a single-threaded executor by default; see
``ros2 run rclcpp_components component_container --help`` for its
``--executor-type`` and ``--isolated`` options.

types
-----

List the component types installed, grouped by package:

.. code-block:: console

   $ ros2 component types
   action_tutorials_cpp
     action_tutorials_cpp::FibonacciActionClient
     action_tutorials_cpp::FibonacciActionServer
   composition
     composition::Talker
   ...

``package_name``
   Only list the component types of this package.

   .. code-block:: console

      $ ros2 component types composition
      composition::Talker
      composition::Listener
      composition::NodeLikeListener
      composition::Server
      composition::Client

An unknown package is reported as an error:

.. code-block:: console

   $ ros2 component types nope
   Unable to find package 'nope'

list
----

List the running containers and their components, with their unique IDs:

.. code-block:: console

   $ ros2 component list
   /ComponentManager
     1  /talker
     2  /listener

``container_node_name``
   Only list the components of this container.

   .. code-block:: console

      $ ros2 component list /ComponentManager
      1  /talker
      2  /listener

``--containers-only``
   Only list the containers.

``--timeout N``
   How long to wait for each container to answer, in seconds (default 5).

load
----

Load a component into a container:

.. code-block:: console

   $ ros2 component load /ComponentManager composition composition::Talker
   Loaded component 1 into '/ComponentManager' container node as '/talker'

``container_node_name``
   The container, as listed by ``ros2 component list``.

``package_name``, ``plugin_name``
   The package and the type of the component, as listed by
   ``ros2 component types``.

``-n NODE_NAME``, ``--node-name NODE_NAME``
   The name of the component node.

``--node-namespace NODE_NAMESPACE``
   The namespace of the component node.

``-r FROM:=TO``, ``--remap-rule FROM:=TO``
   A remapping rule for the component node.
   Can be repeated.

``-p NAME:=VALUE``, ``--parameter NAME:=VALUE``
   A parameter of the component node.
   The value is parsed as YAML.
   Can be repeated.

``--log-level {debug,info,warn,error,fatal}``
   The log level of the component node.

``-e NAME:=VALUE``, ``--extra-argument NAME:=VALUE``
   An argument for the container about this component.
   ``rclcpp`` containers accept these boolean arguments, which set the node
   options of the component: ``use_intra_process_comms``,
   ``forward_global_arguments``, ``enable_rosout``,
   ``start_parameter_services``, ``start_parameter_event_publisher``,
   ``use_clock_thread`` and ``enable_logger_service``.
   Can be repeated.

``-q``, ``--quiet``
   Only print the unique ID and the name of the component:

   .. code-block:: console

      $ ros2 component load /ComponentManager composition composition::Talker -n talker2 --node-namespace /ns -r chatter:=chatter2 -q
      3  /ns/talker2

``--timeout N``
   How long to wait for the container to load the component, in seconds
   (by default, wait forever).

Errors are reported by the container, or when the container is not found:

.. code-block:: console

   $ ros2 component load /ComponentManager composition composition::Nope
   Failed to load component: Failed to find class with the requested plugin name.

   $ ros2 component load /Nope composition composition::Talker
   Unable to find container node '/Nope'

unload
------

Unload components from a container, by unique ID:

.. code-block:: console

   $ ros2 component unload /ComponentManager 1
   Unloaded component 1 from '/ComponentManager' container node

``component_uid``
   The unique IDs of the components to unload, as listed by
   ``ros2 component list``.
   Several IDs can be given.

``-q``, ``--quiet``
   Only print the unique IDs of the unloaded components.

``--timeout N``
   How long to wait for the container to unload each component, in seconds
   (by default, wait forever).

An unknown ID is reported as an error:

.. code-block:: console

   $ ros2 component unload /ComponentManager 99
   Failed to unload component 99 from '/ComponentManager' container node
       No node found with unique_id: 99

standalone
----------

Start a new container and load one component into it:

.. code-block:: console

   $ ros2 component standalone composition composition::Talker
   [INFO] [1796942846.573497812] [standalone_container_5e9bb07bfb5c]: Instantiate class: rclcpp_components::NodeFactoryTemplate<composition::Talker>
   [INFO] [1796942847.580010511] [talker]: Publishing: 'Hello World: 1'
   ...

The command keeps running, with the container, until ``Ctrl-C``.
``SIGINT`` and ``SIGTERM`` are forwarded to the container, so stopping the
command also stops the container.
If the component fails to load, the container is stopped and the error is
reported:

.. code-block:: console

   $ ros2 component standalone composition composition::Nope
   [ERROR] [1796943771.223680690] [standalone_container_e80f434ab41b]: Failed to find class with the requested plugin name 'composition::Nope' in the loaded library
   [INFO] [1796943771.225873324] [rclcpp]: signal_handler(signum=2)
   Failed to load component: Failed to find class with the requested plugin name.

It accepts the same component options as ``load`` (``-n``,
``--node-namespace``, ``-r``, ``-p``, ``--log-level``, ``-e``), and:

``-c CONTAINER_NODE_NAME``, ``--container-node-name CONTAINER_NODE_NAME``
   The name of the container node, without a leading ``/``
   (default ``standalone_container_`` followed by a random ID).
   An invalid name is reported before starting the container.

``--executor-type {single-threaded,multi-threaded,events-cbg}``
   The executor of the container (default ``single-threaded``).

``--isolated``
   Give each component its own executor.

Daemon options
--------------

``list``, ``load`` and ``unload`` accept the usual options to find the
containers:

``--no-daemon``
   Do not use the ``ros2`` daemon, and discover the ROS graph directly.

``--spin-time SPIN_TIME``
   How long to wait for discovery when not using the daemon, in seconds.

``-s``, ``--use-sim-time``
   Use the simulation time.
