ros2component
=============

``ros2component`` provides the ``ros2 component`` command, used to find the
installed components and to load them into running containers.

A component is a node built as a shared library, so that several nodes can
run in one process, called a container.
Components that share a container can use intra-process communication, which
avoids serializing and copying messages.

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
   * - ``types``
     - List the component types installed, by package.
   * - ``list``
     - List the running containers and the components loaded in them.
   * - ``load``
     - Load a component into a running container.
   * - ``unload``
     - Unload components from a running container.
   * - ``standalone``
     - Start a new container and load one component into it.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

How it works
------------

.. image:: images/component.png
   :alt: load, unload and list call the load_node, unload_node and list_nodes services of the container; the container loads the component library found in the ament index and creates the node; types reads the ament index; standalone starts component_container and loads the component into it

* A container is a node that offers three services under
  ``<container name>/_container/``: ``load_node``, ``unload_node`` and
  ``list_nodes``.
  ``rclcpp_components`` provides the ``component_container`` executable.
* ``list``, ``load`` and ``unload`` find the containers in the ROS graph,
  through the ``ros2`` daemon, and call these services.
* When it loads a component, the container finds its library in the ament
  index, creates the node and gives it a unique ID within the container.
  That ID is used to unload it.
* ``types`` only reads the ``rclcpp_components`` resources of the ament
  index, where packages register their components.
* ``standalone`` starts a ``component_container`` and loads one component
  into it, so the component runs on its own, like a normal node.

Names
-----

Container names passed to ``list``, ``load`` and ``unload`` can be given with
or without the leading ``/`` (``ComponentManager`` is the same as
``/ComponentManager``).
Component types are written ``<namespace>::<class>``, as listed by
``ros2 component types``, for example ``composition::Talker``.
