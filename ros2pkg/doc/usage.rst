Usage
=====

Except for ``create``, the verbs only read the packages installed in the
sourced workspaces, so none of the examples on this page need a running
node.
The paths below are those of a source build in ``~/ros2_rolling``; yours
depend on where ROS 2 is installed.

create
------

Create a new package in the current directory:

.. code-block:: console

   $ ros2 pkg create my_cpp_pkg --node-name my_node --license Apache-2.0 --dependencies rclcpp
   going to create a new package
   package name: my_cpp_pkg
   destination directory: /home/user/ros2_ws/src
   package format: 3
   version: 0.0.0
   description: TODO: Package description
   maintainer: ['Jane Doe <jane@example.com>']
   licenses: ['Apache-2.0']
   build type: ament_cmake
   dependencies: ['rclcpp']
   node_name: my_node
   creating folder ./my_cpp_pkg
   creating ./my_cpp_pkg/package.xml
   creating source and include folder
   creating folder ./my_cpp_pkg/src
   creating folder ./my_cpp_pkg/include/my_cpp_pkg
   creating ./my_cpp_pkg/CMakeLists.txt
   creating ./my_cpp_pkg/src/my_node.cpp

The package is not built.
See :doc:`tutorials` for how to build and run it.

``package_name``
   The name of the package, and of the directory created for it.
   The command fails if the directory already exists.

``--build-type {ament_cmake,ament_python,cmake,ament_cargo}``
   The build type of the package (default ``ament_cmake``):

   * ``ament_cmake``: a C++ package built with CMake and ament
     (``CMakeLists.txt``, ``src/``, ``include/<package>/``).
   * ``ament_python``: a Python package (``setup.py``, ``setup.cfg``,
     ``<package>/``, ``resource/`` and linter tests in ``test/``).
     A package of this type cannot be named ``test``.
   * ``cmake``: a plain CMake C++ package, without ament.
     It installs its ``package.xml`` and registers itself in the ament index,
     so ``ros2 pkg`` and ``ros2 run`` find it when its install prefix is in
     ``AMENT_PREFIX_PATH``.
     colcon only adds the prefix of a ``cmake`` package to
     ``AMENT_PREFIX_PATH`` when it is shared with ament packages, for example
     with ``colcon build --merge-install``.
   * ``ament_cargo``: a Rust package (``Cargo.toml``, ``src/main.rs``) that
     uses ``rclrs``.

``--node-name NODE_NAME``
   Also create an executable with this name, which prints a hello message.

   * C++: ``src/<node name>.cpp``, built and installed by ``CMakeLists.txt``.
   * Python: ``<package>/<node name>.py``, registered as a
     ``console_scripts`` entry point in ``setup.py``.
   * Rust: the binary is always named after the package; ``--node-name`` is
     the name of the node it creates.

``--library-name LIBRARY_NAME``
   Also create a library with this name.

   * C++: ``src/<library name>.cpp`` and
     ``include/<package>/<library name>.hpp``, built as a shared library and
     exported by ``CMakeLists.txt``.
     The build tool dependency becomes ``ament_cmake_ros``.
   * Python: a ``<package>/<library name>/`` subpackage.

   If ``--node-name`` and ``--library-name`` are equal, the node is renamed
   to ``<node name>_node`` and a warning is printed.

``--dependencies DEPENDENCIES [DEPENDENCIES ...]``
   Packages added as ``<depend>`` to ``package.xml`` (and to
   ``CMakeLists.txt`` or ``Cargo.toml``).
   As it takes several values, write it after the package name: in
   ``ros2 pkg create --dependencies rclcpp my_pkg``, ``my_pkg`` is taken as a
   second dependency.

``--license LICENSE``
   The license of the package.
   With one of the supported license identifiers, a ``LICENSE`` file is
   also created; with any other string, a warning is printed on the standard
   error.
   Pass ``?`` to list the supported licenses:

   .. code-block:: console

      $ ros2 pkg create --license ? my_pkg
      Supported licenses:
      Apache-2.0
      BSL-1.0
      BSD-2-Clause
      BSD-3-Clause
      GPL-3.0-only
      LGPL-3.0-only
      MIT
      MIT-0

``--description DESCRIPTION``
   The description in ``package.xml``.

``--maintainer-name MAINTAINER_NAME``, ``--maintainer-email MAINTAINER_EMAIL``
   The maintainer in ``package.xml``.
   By default they are taken from ``git config user.name`` and
   ``git config user.email``, or from the user name.

``--destination-directory DESTINATION_DIRECTORY``
   Create the package in this directory instead of the current one.
   An error is reported if it cannot be created:

   .. code-block:: console

      $ ros2 pkg create my_pkg --destination-directory /opt/not_mine
      ...
      Unable to create the package: [Errno 13] Permission denied: '/opt/not_mine'

``--package-format {2,3}``
   The format of ``package.xml`` (default ``3``).

list
----

List the installed packages:

.. code-block:: console

   $ ros2 pkg list
   action_msgs
   action_tutorials_cpp
   action_tutorials_py
   ...

executables
-----------

List the executables of a package, one per line, after the package name:

.. code-block:: console

   $ ros2 pkg executables turtlesim
   turtlesim draw_square
   turtlesim mimic
   turtlesim turtle_teleop_key
   turtlesim turtlesim_node

Without a package name, the executables of all the packages are listed.
These are the executables that ``ros2 run <package> <executable>`` can run.

``--full-path``
   Print the full path of each executable instead.

   .. code-block:: console

      $ ros2 pkg executables turtlesim --full-path
      /home/user/ros2_rolling/install/lib/turtlesim/draw_square
      /home/user/ros2_rolling/install/lib/turtlesim/mimic
      /home/user/ros2_rolling/install/lib/turtlesim/turtle_teleop_key
      /home/user/ros2_rolling/install/lib/turtlesim/turtlesim_node

An unknown package is reported as an error:

.. code-block:: console

   $ ros2 pkg executables nope
   Package 'nope' not found

prefix
------

Print the prefix where a package is installed:

.. code-block:: console

   $ ros2 pkg prefix turtlesim
   /home/user/ros2_rolling/install

``--share``
   Print the ``share`` directory of the package instead, where its
   ``package.xml``, launch files and other resources are installed.

   .. code-block:: console

      $ ros2 pkg prefix --share turtlesim
      /home/user/ros2_rolling/install/share/turtlesim

An unknown package is reported as an error:

.. code-block:: console

   $ ros2 pkg prefix nope
   Package 'nope' not found

xml
---

Print the ``package.xml`` of a package:

.. code-block:: console

   $ ros2 pkg xml turtlesim
   <package format="3">
     <name>turtlesim</name>
     <version>1.11.3</version>
     <description>
       turtlesim is a tool made for teaching ROS and ROS packages.
     </description>
     ...

``-t TAG``, ``--tag TAG``
   Only print the text of the given tag, once per occurrence.
   A tag that contains other tags is printed as XML.
   Nested tags are written as a path.

   .. code-block:: console

      $ ros2 pkg xml turtlesim -t version
      1.11.3

      $ ros2 pkg xml turtlesim -t depend
      ament_index_cpp
      geometry_msgs
      rcl_interfaces
      rclcpp
      rclcpp_action
      std_srvs
      turtlesim_msgs

      $ ros2 pkg xml turtlesim -t export
      <export>
        <build_type>ament_cmake</build_type>
      </export>

      $ ros2 pkg xml turtlesim -t export/build_type
      ament_cmake

   A tag that is not in the manifest is reported as an error:

   .. code-block:: console

      $ ros2 pkg xml turtlesim -t member_of_group
      XML tag not found
