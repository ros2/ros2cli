Usage
=====

.. code-block:: console

   $ ros2 run [--prefix PREFIX] [package_name] [executable_name] [argv ...]

The examples on this page use the ``demo_nodes_cpp`` package.

Running an executable
---------------------

Give the package and the executable:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker
   [INFO] [1796939046.927606590] [talker]: Publishing: 'Hello World: 1'
   [INFO] [1796939047.927574592] [talker]: Publishing: 'Hello World: 2'
   ...

``ros2 pkg executables <package>`` lists the executables that can be run.

Stop the executable with ``Ctrl-C``.

``package_name``
   The package of the executable.
   Without it, ``ros2 run`` lets you pick a package and then an executable
   interactively.
   This needs a terminal.

``executable_name``
   The executable to run.
   Without it, ``ros2 run`` lets you pick one of the executables of the
   package interactively.
   This needs a terminal.

Errors are reported for an unknown package, an unknown executable or a
package without executables:

.. code-block:: console

   $ ros2 run nope talker
   Package 'nope' not found

   $ ros2 run demo_nodes_cpp nope
   Executable 'nope' not found in package 'demo_nodes_cpp'

   $ ros2 run std_msgs
   No executables found in package 'std_msgs'

Passing arguments
-----------------

``argv``
   Everything after the executable name is passed to the executable, even if
   it looks like an option of ``ros2 run``, including ``--``.

ROS arguments go after ``--ros-args``.
For example, to rename the node, remap a topic and set a parameter:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker --ros-args -r __node:=my_talker -r chatter:=my_chatter -p use_sim_time:=false

See the `ROS 2 documentation on node arguments
<https://docs.ros.org/en/rolling/Developer-Tools/Launch/Node-arguments.html>`_ for
all the ROS arguments.

Running through another command
-------------------------------

``--prefix PREFIX``
   A command to put before the executable, such as a debugger or a
   profiler.
   Wrap it in quotes if it has spaces.
   It must be given before the package name.

   For example, to run the talker in ``gdb``:

   .. code-block:: console

      $ ros2 run --prefix 'gdb -ex run --args' demo_nodes_cpp talker
      Reading symbols from /home/user/ros2_rolling/install/lib/demo_nodes_cpp/talker...
      Starting program: /home/user/ros2_rolling/install/lib/demo_nodes_cpp/talker
      ...

   ``Ctrl-C`` then stops the program in ``gdb``, where ``bt`` prints the
   stack trace.

   Or to set an environment variable only for this executable:

   .. code-block:: console

      $ ros2 run --prefix 'env RCUTILS_CONSOLE_OUTPUT_FORMAT={severity}:{message}' demo_nodes_cpp talker
      INFO:Publishing: 'Hello World: 1'
      INFO:Publishing: 'Hello World: 2'
      ...

Signals and exit code
---------------------

``ros2 run`` forwards ``SIGINT`` and ``SIGTERM`` to the executable and
prints a message on the standard error when it receives one:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker
   [INFO] [1796939060.526051275] [talker]: Publishing: 'Hello World: 1'
   ^C[ros2run]: Received signal: Interrupt
   [INFO] [1796939061.337955652] [rclcpp]: signal_handler(signum=2)

``ros2 run`` exits with the exit code of the executable.
When it fails, a message is printed on the standard error:

.. code-block:: console

   $ ros2 run --prefix false demo_nodes_cpp talker
   [ros2run]: Process exited with failure 1

When the executable is killed by a signal ``N``, ``ros2 run`` exits with
``128 + N``, like a shell does.
Here the talker is killed with ``pkill -KILL -x talker`` from another
terminal:

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker
   [INFO] [1796942118.794136021] [talker]: Publishing: 'Hello World: 1'
   [ros2run]: Killed

   $ echo $?
   137
