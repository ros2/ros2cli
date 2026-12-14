Tutorials
=========

Driving the turtle
------------------

This tutorial starts two ``turtlesim`` executables with ``ros2 run``, one of
them with ROS arguments.

List the executables of ``turtlesim``:

.. code-block:: console

   $ ros2 pkg executables turtlesim
   turtlesim draw_square
   turtlesim mimic
   turtlesim turtle_teleop_key
   turtlesim turtlesim_node

In a first terminal, start the simulator.
The arguments after ``--ros-args`` rename the node to ``my_sim`` and set
its background color parameters:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node --ros-args -r __node:=my_sim -p background_r:=40 -p background_g:=120 -p background_b:=60
   [INFO] [1796939236.019618586] [my_sim]: Starting turtlesim with node name /my_sim
   [INFO] [1796939236.025800932] [my_sim]: Spawning turtle [turtle1] at x=[5.544445], y=[5.544445], theta=[0.000000]

In a second terminal, check that the arguments were applied:

.. code-block:: console

   $ ros2 node list
   /my_sim

   $ ros2 param get /my_sim background_g
   Integer value is: 120

In the same terminal, start the keyboard teleoperation:

.. code-block:: console

   $ ros2 run turtlesim turtle_teleop_key
   Reading from keyboard
   ---------------------------
   Use arrow keys to move the turtle.
   Use g|b|v|c|d|e|r|t keys to rotate to absolute orientations. 'f' to cancel a rotation.
   'q' to quit.

With this terminal focused, the arrow keys move the turtle:

.. image:: images/turtlesim_teleop.png
   :alt: turtlesim window with a green background and the path the turtle drew while driven with the arrow keys

Press ``q`` to quit the teleoperation, and ``Ctrl-C`` in the first terminal
to stop the simulator:

.. code-block:: console

   ^C[ros2run]: Received signal:  Interrupt
   [INFO] [1796939241.242756900] [rclcpp]: signal_handler(signum=2)

Debugging a node
----------------

``--prefix`` runs the executable through another command.
To run the C++ talker in ``gdb``:

.. code-block:: console

   $ ros2 run --prefix 'gdb -ex run --args' demo_nodes_cpp talker
   Reading symbols from /home/user/ros2_rolling/install/lib/demo_nodes_cpp/talker...
   Starting program: /home/user/ros2_rolling/install/lib/demo_nodes_cpp/talker
   [INFO] [1796939207.150080474] [talker]: Publishing: 'Hello World: 1'
   [INFO] [1796939208.150055126] [talker]: Publishing: 'Hello World: 2'

``Ctrl-C`` stops the program and gives the ``gdb`` prompt, where ``bt``
prints the stack trace:

.. code-block:: console

   ^C
   Thread 1 "talker" received signal SIGINT, Interrupt.
   (gdb) bt 3
   #0  __syscall_cancel_arch () at ../sysdeps/unix/sysv/linux/x86_64/syscall_cancel.S:56
   #1  0x00007ffff68a03ec in __internal_syscall_cancel (...) at ./nptl/cancellation.c:49
   #2  0x00007ffff68a07c7 in __futex_abstimed_wait_common64 (...) at ./nptl/futex-internal.c:57
   (More stack frames follow...)
   (gdb) quit
   A debugging session is active.

           Inferior 1 [process 2775169] will be killed.

   Quit anyway? (y or n) y

The executable has no debugging symbols unless the package was built with
them, for example with
``colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo``.
