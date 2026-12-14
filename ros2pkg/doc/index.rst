ros2pkg
=======

``ros2pkg`` provides the ``ros2 pkg`` command, used to create new ROS 2
packages and to find the installed ones, their executables and their
manifest.

.. toctree::
   :maxdepth: 2

   usage
   tutorials
   API reference <modules>

Verbs
-----

.. list-table::
   :header-rows: 1
   :widths: 15 85

   * - Verb
     - Description
   * - ``create``
     - Create a new package from a template (C++, Python, CMake or Rust).
   * - ``list``
     - List the installed packages.
   * - ``executables``
     - List the executables of one package, or of all packages.
   * - ``prefix``
     - Print the install prefix or the ``share`` directory of a package.
   * - ``xml``
     - Print the ``package.xml`` of a package, or the value of one tag.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

How it works
------------

.. image:: images/pkg.png
   :alt: ros2 pkg create generates the package sources; colcon build installs them in a prefix; list and prefix read the ament index, executables and ros2 run read lib/<package>, xml and prefix --share read share/<package>/package.xml

* ``create`` writes a new package in the current directory (or in
  ``--destination-directory``).
  The package is not built: build it with ``colcon build`` and source the
  workspace to use it.
* The other verbs only look at the installed packages of the sourced
  workspaces, so they need no running ROS system:

  * ``list`` and ``prefix`` read the ``packages`` resources of the ament
    index.
  * ``executables`` lists the executable files in ``<prefix>/lib/<package>``,
    the same place where ``ros2 run`` looks for them.
  * ``xml`` reads ``<prefix>/share/<package>/package.xml``.
