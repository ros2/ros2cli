Tutorials
=========

Composing a talker and a listener
---------------------------------

This tutorial runs the talker and the listener of the ``composition``
package as components of one container, instead of as two processes.

In a first terminal, start an empty container:

.. code-block:: console

   $ ros2 run rclcpp_components component_container

In a second terminal, check that the container is running and has no
components yet, and list the components of ``composition``:

.. code-block:: console

   $ ros2 component list
   /ComponentManager

   $ ros2 component types composition
   composition::Talker
   composition::Listener
   composition::NodeLikeListener
   composition::Server
   composition::Client

Load the talker and the listener:

.. code-block:: console

   $ ros2 component load /ComponentManager composition composition::Talker
   Loaded component 1 into '/ComponentManager' container node as '/talker'

   $ ros2 component load /ComponentManager composition composition::Listener
   Loaded component 2 into '/ComponentManager' container node as '/listener'

The first terminal shows the container loading the libraries, and then the
two nodes talking, from the same process:

.. code-block:: console

   [INFO] [1796942913.737875384] [ComponentManager]: Load Library: /home/user/ros2_rolling/install/lib/libtalker_component.so
   [INFO] [1796942913.738706489] [ComponentManager]: Found class: rclcpp_components::NodeFactoryTemplate<composition::Talker>
   [INFO] [1796942913.738721440] [ComponentManager]: Instantiate class: rclcpp_components::NodeFactoryTemplate<composition::Talker>
   [INFO] [1796942914.599661140] [ComponentManager]: Load Library: /home/user/ros2_rolling/install/lib/liblistener_component.so
   [INFO] [1796942914.600327713] [ComponentManager]: Found class: rclcpp_components::NodeFactoryTemplate<composition::Listener>
   [INFO] [1796942914.600344430] [ComponentManager]: Instantiate class: rclcpp_components::NodeFactoryTemplate<composition::Listener>
   [INFO] [1796942914.745111980] [talker]: Publishing: 'Hello World: 1'
   [INFO] [1796942914.745427329] [listener]: I heard: [Hello World: 1]
   [INFO] [1796942915.745040536] [talker]: Publishing: 'Hello World: 2'
   [INFO] [1796942915.745246478] [listener]: I heard: [Hello World: 2]

The components are nodes like any other:

.. code-block:: console

   $ ros2 component list
   /ComponentManager
     1  /talker
     2  /listener

   $ ros2 node list
   /ComponentManager
   /listener
   /talker

Unload the talker by its unique ID.
The listener keeps running, but hears nothing more:

.. code-block:: console

   $ ros2 component unload /ComponentManager 1
   Unloaded component 1 from '/ComponentManager' container node

   $ ros2 component list
   /ComponentManager
     2  /listener

Press ``Ctrl-C`` in the first terminal to stop the container and its
components.

Running a component on its own
------------------------------

``standalone`` starts a container with one component, which is handy to try
a component without writing a launch file.
Run the parameter blackboard of ``demo_nodes_cpp`` in a container named
``blackboard_container``, with a node name and two parameters:

.. code-block:: console

   $ ros2 component standalone demo_nodes_cpp demo_nodes_cpp::ParameterBlackboard -c blackboard_container -n blackboard -p robot_name:=r2d2 -p max_speed:=1.5
   [INFO] [1796942927.729230991] [blackboard_container]: Load Library: /home/user/ros2_rolling/install/lib/libparameter_blackboard_library.so
   [INFO] [1796942927.729617510] [blackboard_container]: Found class: rclcpp_components::NodeFactoryTemplate<demo_nodes_cpp::ParameterBlackboard>
   [INFO] [1796942927.729631740] [blackboard_container]: Instantiate class: rclcpp_components::NodeFactoryTemplate<demo_nodes_cpp::ParameterBlackboard>
   [INFO] [1796942927.735482356] [blackboard]: Parameter blackboard node named '/blackboard' ready, and serving '8' parameters already!

In a second terminal, check the container and the parameters:

.. code-block:: console

   $ ros2 component list
   /blackboard_container
     1  /blackboard

   $ ros2 param get /blackboard robot_name
   String value is: r2d2

   $ ros2 param get /blackboard max_speed
   Double value is: 1.5

Press ``Ctrl-C`` in the first terminal to stop the container.
