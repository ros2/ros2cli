ros2param
=========

``ros2param`` provides the ``ros2 param`` command, used to list, get, set,
save and load the parameters of running ROS nodes.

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
   * - ``list``
     - List the parameters of one node or of all nodes.
   * - ``get``
     - Print the value of one or more parameters.
   * - ``set``
     - Set the value of one or more parameters.
   * - ``describe``
     - Show the type, description and constraints of parameters.
   * - ``delete``
     - Delete a parameter.
   * - ``dump``
     - Print all the parameters of a node as a YAML parameter file.
   * - ``load``
     - Set the parameters of a node from a YAML parameter file.

See :doc:`usage` for the options of each verb and :doc:`tutorials` for
step-by-step examples.

How it works
------------

Every node offers a set of parameter services, named after the node.
``ros2 param`` calls them:

.. image:: images/services.png
   :alt: list and dump call list_parameters; get and dump call get_parameters; set, delete and load call set_parameters; set --atomic calls set_parameters_atomically; describe calls describe_parameters

Before calling them, the verbs check that the node exists in the graph,
using the ``ros2`` daemon.

Node names
----------

Node names can be given with or without the leading ``/``
(``ros2 param list turtlesim`` is the same as
``ros2 param list /turtlesim``).

Hidden nodes (with a name starting with ``_``) are only found with
``--include-hidden-nodes``.

Common options
--------------

``--timeout N``
   Seconds to wait for the node to appear in the graph (default ``1``).
   Not available for ``list``.

``--service-timeout N``
   Seconds to wait for the response of the parameter service.
   By default it waits forever, except for ``list``, which waits ``5``
   seconds.

``--no-daemon``, ``--spin-time``, ``--use-sim-time``
   Common options of the ``ros2`` command (see the ``ros2cli``
   documentation).

Parameter values
----------------

``set`` reads the value as YAML, so its type is inferred:

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Value
     - Type
   * - ``true``, ``false``
     - boolean
   * - ``42``
     - integer
   * - ``1.5``
     - double
   * - ``hello``, ``'42'``
     - string
   * - ``'[1, 2, 3]'``
     - integer array
   * - ``'[1.0, 2.5]'``
     - double array
   * - ``'[true, false]'``
     - boolean array
   * - ``"['a', 'b']"``
     - string array

A value of the wrong type is rejected by the node when the parameter has a
fixed type.
