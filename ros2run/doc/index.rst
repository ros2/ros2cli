ros2run
=======

``ros2run`` provides the ``ros2 run`` command, used to run an executable of
a ROS 2 package without knowing where it is installed.

.. toctree::
   :maxdepth: 2

   usage
   tutorials
   API reference <modules>

.. code-block:: console

   $ ros2 run <package> <executable> [arguments...]

See :doc:`usage` for the options and :doc:`tutorials` for step-by-step
examples.

How it works
------------

.. image:: images/run.png
   :alt: ros2 run finds the prefix of the package in the ament index, finds the executable in <prefix>/lib/<package>, starts it as a child process, forwards SIGINT and SIGTERM to it and returns its exit code

1. ``ros2 run`` finds the install prefix of the package in the ament index
   of the sourced workspaces.
2. It looks for an executable file with the given name in
   ``<prefix>/lib/<package>``.
   These are the executables listed by ``ros2 pkg executables <package>``.
3. It starts the executable as a child process, with the given arguments,
   and waits for it to finish.
   With ``--prefix``, the executable is started through another command,
   such as a debugger.

While it waits, ``ros2 run`` forwards ``SIGINT`` and ``SIGTERM`` to the
executable, so stopping ``ros2 run`` also stops the executable.
When the executable exits, ``ros2 run`` exits with the same code, or with
``128 + N`` if the executable was killed by signal ``N``.

``ros2 run`` starts one executable.
To start several nodes at once, with their configuration, use
``ros2 launch``.
