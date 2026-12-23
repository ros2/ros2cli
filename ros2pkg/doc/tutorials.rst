Tutorials
=========

Creating a Python package
-------------------------

Create a workspace and, in its ``src`` directory, a Python package with one
executable:

.. code-block:: console

   $ mkdir -p ~/ros2_ws/src
   $ cd ~/ros2_ws/src
   $ ros2 pkg create my_py_pkg --build-type ament_python --node-name my_node --dependencies rclpy --license Apache-2.0
   going to create a new package
   package name: my_py_pkg
   ...
   creating ./my_py_pkg/my_py_pkg/my_node.py

The package contains:

.. code-block:: text

   my_py_pkg/
   ├── LICENSE
   ├── my_py_pkg/
   │   ├── __init__.py
   │   ├── my_node.py
   │   └── py.typed
   ├── package.xml
   ├── resource/
   │   └── my_py_pkg
   ├── setup.cfg
   ├── setup.py
   └── test/
       ├── test_copyright.py
       ├── test_flake8.py
       ├── test_mypy.py
       ├── test_pep257.py
       └── test_xmllint.py

``my_node.py`` only prints a message; it is the place to write your node:

.. code-block:: python

   def main() -> None:
       print('Hi from my_py_pkg.')


   if __name__ == '__main__':
       main()

Build the workspace and source it:

.. code-block:: console

   $ cd ~/ros2_ws
   $ colcon build --packages-select my_py_pkg
   Starting >>> my_py_pkg
   Finished <<< my_py_pkg [0.95s]

   Summary: 1 package finished [1.04s]
   $ source install/setup.bash

The package is now installed, and ``ros2 pkg`` can find it:

.. code-block:: console

   $ ros2 pkg list | grep my_py
   my_py_pkg

   $ ros2 pkg executables my_py_pkg
   my_py_pkg my_node

   $ ros2 pkg prefix my_py_pkg
   /home/user/ros2_ws/install/my_py_pkg

   $ ros2 pkg xml my_py_pkg -t license
   Apache-2.0

Run the executable:

.. code-block:: console

   $ ros2 run my_py_pkg my_node
   Hi from my_py_pkg.

For a C++ package, leave out ``--build-type`` (it defaults to
``ament_cmake``) and use ``--dependencies rclcpp``.
The steps to build and run it are the same.

Exploring an installed package
------------------------------

``ros2 pkg`` also helps to find your way in a package you did not write.
Take ``turtlesim``:

.. code-block:: console

   $ ros2 pkg list | grep turtlesim
   turtlesim
   turtlesim_msgs

List what it can run:

.. code-block:: console

   $ ros2 pkg executables turtlesim
   turtlesim draw_square
   turtlesim mimic
   turtlesim turtle_teleop_key
   turtlesim turtlesim_node

Find its ``share`` directory, where its launch files are installed:

.. code-block:: console

   $ ls $(ros2 pkg prefix --share turtlesim)/launch
   multisim.launch.py

Read its manifest to see its license and what it depends on:

.. code-block:: console

   $ ros2 pkg xml turtlesim -t license
   BSD

   $ ros2 pkg xml turtlesim -t depend
   ament_index_cpp
   geometry_msgs
   rcl_interfaces
   rclcpp
   rclcpp_action
   std_srvs
   turtlesim_msgs
