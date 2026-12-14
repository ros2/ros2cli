Tutorials
=========

Changing the background of turtlesim
------------------------------------

In a first terminal, start turtlesim:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node

In a second terminal, find the parameters that control the background:

.. code-block:: console

   $ ros2 param list /turtlesim --filter 'back.*'
     background_b
     background_g
     background_r

Check their current values and their allowed range:

.. code-block:: console

   $ ros2 param get /turtlesim background_r background_g background_b
   background_r:
     Integer value is: 69
   background_g:
     Integer value is: 86
   background_b:
     Integer value is: 255
   $ ros2 param describe /turtlesim background_r
   Parameter name: background_r
     Type: integer
     Description: Red channel of the background color
     Constraints:
       Min value: 0
       Max value: 255
       Step: 1

Set the three of them in one command:

.. code-block:: console

   $ ros2 param set /turtlesim background_r 150 background_g 0 background_b 0
   background_r: Set parameter successful
   background_g: Set parameter successful
   background_b: Set parameter successful

The background changes right away:

.. image:: images/turtlesim_background.png
   :alt: The turtlesim window with a blue background before and a red background after setting the parameters

Saving the parameters and starting with them
--------------------------------------------

With turtlesim from the previous tutorial still running with a red
background, save its parameters to a file:

.. code-block:: console

   $ ros2 param dump /turtlesim > turtlesim.yaml
   $ cat turtlesim.yaml
   /turtlesim:
     ros__parameters:
       background_b: 0
       background_g: 0
       background_r: 150
       holonomic: false
       qos_overrides:
         /parameter_events:
           publisher:
             depth: 1000
             durability: volatile
             history: keep_last
             reliability: reliable
       start_type_description_service: true
       use_sim_time: false

Stop turtlesim with :kbd:`Ctrl-C` and start it again with the file.
It starts with the red background:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node --ros-args --params-file turtlesim.yaml

.. code-block:: console

   $ ros2 param get /turtlesim background_r
   Integer value is: 150

The file can also be applied to the running node with ``load``.
Change a value and load the file to restore it:

.. code-block:: console

   $ ros2 param set /turtlesim background_g 200
   Set parameter successful
   $ ros2 param load /turtlesim turtlesim.yaml
   Set parameter background_b successful
   Set parameter background_g successful
   Set parameter background_r successful
   ...
   $ ros2 param get /turtlesim background_g
   Integer value is: 0

``load`` reports the read-only parameters of the file as failed, because
they can only be set when the node starts.
To avoid it, remove them from the file.
