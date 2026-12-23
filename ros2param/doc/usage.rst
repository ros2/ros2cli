Usage
=====

The examples on this page use ``turtlesim`` and the ``talker`` demo node.
Start each one in its own terminal:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node

.. code-block:: console

   $ ros2 run demo_nodes_cpp talker

Run ``ros2 param <verb> --help`` for the full list of options of each verb.

list
----

List the parameters of a node:

.. code-block:: console

   $ ros2 param list /turtlesim
     background_b
     background_g
     background_r
     holonomic
     qos_overrides./parameter_events.publisher.depth
     qos_overrides./parameter_events.publisher.durability
     qos_overrides./parameter_events.publisher.history
     qos_overrides./parameter_events.publisher.reliability
     start_type_description_service
     use_sim_time

Without a node name, the parameters of all nodes are listed:

.. code-block:: console

   $ ros2 param list
   /talker:
     qos_overrides./parameter_events.publisher.depth
     ...
     use_sim_time
   /turtlesim:
     background_b
     ...

``--param-type``
   Also print the type of each parameter.

   .. code-block:: console

      $ ros2 param list /turtlesim --param-type
        background_b (type: integer)
        background_g (type: integer)
        background_r (type: integer)
        holonomic (type: boolean)
        ...

``--filter REGEX``
   Only list the parameters whose name matches the regular expression
   (from the start of the name).

   .. code-block:: console

      $ ros2 param list /turtlesim --filter 'back.*'
        background_b
        background_g
        background_r

``--param-prefixes PREFIX [PREFIX ...]``
   Only list the parameters under the given prefixes.
   A prefix is a namespace of the parameter name, separated by ``.``, not
   just the first characters: ``qos_overrides`` matches
   ``qos_overrides.<...>`` but ``qos`` matches nothing.

   .. code-block:: console

      $ ros2 param list /turtlesim --param-prefixes qos_overrides
        qos_overrides./parameter_events.publisher.depth
        qos_overrides./parameter_events.publisher.durability
        qos_overrides./parameter_events.publisher.history
        qos_overrides./parameter_events.publisher.reliability

An unknown node is reported as an error:

.. code-block:: console

   $ ros2 param list /nope
   Node not found

get
---

Print the value of a parameter, with its type:

.. code-block:: console

   $ ros2 param get /turtlesim background_r
   Integer value is: 69

Several parameters of the same node can be given:

.. code-block:: console

   $ ros2 param get /turtlesim background_r background_g
   background_r:
     Integer value is: 69
   background_g:
     Integer value is: 86

With only a parameter name, the parameter is read from every node that has
it:

.. code-block:: console

   $ ros2 param get use_sim_time
   /talker:
     Boolean value is: False
   /turtlesim:
     Boolean value is: False

``--hide-type``
   Only print the value.

   .. code-block:: console

      $ ros2 param get /turtlesim background_r --hide-type
      69
      $ ros2 param get use_sim_time --hide-type
      /talker: False
      /turtlesim: False

Run ``ros2 param get`` without arguments in an interactive terminal to choose
the node and then the parameter in `fzf <https://github.com/junegunn/fzf>`_.
With only the name of a running node, such as ``ros2 param get /turtlesim``,
only the parameter is chosen. A name with a leading ``/`` is always taken as a
node name, because parameter names cannot start with ``/``.

A parameter that does not exist is reported:

.. code-block:: console

   $ ros2 param get /turtlesim nope
   Parameter(s) 'nope' not available on node

set
---

Set a parameter.
The value is parsed as YAML (see :doc:`index` for how types are inferred):

.. code-block:: console

   $ ros2 param set /turtlesim background_r 150
   Set parameter successful

Several parameters can be set at once, as ``name value`` pairs:

.. code-block:: console

   $ ros2 param set /turtlesim background_g 0 background_b 0
   background_g: Set parameter successful
   background_b: Set parameter successful

The node can reject a value, for example if it is out of range, of the wrong
type, or the parameter is not declared:

.. code-block:: console

   $ ros2 param set /turtlesim background_r 300
   Setting parameter failed: Parameter {background_r} doesn't comply with integer range.
   $ ros2 param set /turtlesim background_r hello
   Setting parameter failed: Wrong parameter type, parameter {background_r} is of type {integer}, setting it to {string} is not allowed.
   $ ros2 param set /turtlesim new_param 1
   Setting parameter failed: parameter 'new_param' cannot be set because it was not declared

``--atomic``
   Set all the parameters or none of them:

   .. code-block:: console

      $ ros2 param set /turtlesim background_g 10 background_b 999 --atomic
      Setting parameters atomically failed: Parameter {background_b} doesn't comply with integer range.
      $ ros2 param get /turtlesim background_g
      Integer value is: 0

describe
--------

Show the type, description and constraints of one or more parameters:

.. code-block:: console

   $ ros2 param describe /turtlesim background_r holonomic
   Parameter name: background_r
     Type: integer
     Description: Red channel of the background color
     Constraints:
       Min value: 0
       Max value: 255
       Step: 1
   Parameter name: holonomic
     Type: boolean
     Description: If true, then turtles will be holonomic
     Constraints:

Read-only parameters can only be set when the node starts:

.. code-block:: console

   $ ros2 param describe /turtlesim qos_overrides./parameter_events.publisher.depth
   Parameter name: qos_overrides./parameter_events.publisher.depth
     Type: integer
     Description: qos policy {depth} for publisher {/parameter_events}
     Constraints:
       Read only: true

delete
------

Delete a parameter.
Only parameters that the node allows to be undeclared can be deleted, such
as the ones of ``parameter_blackboard``:

.. code-block:: console

   $ ros2 run demo_nodes_cpp parameter_blackboard

.. code-block:: console

   $ ros2 param set /parameter_blackboard max_speed 1.5
   Set parameter successful
   $ ros2 param delete /parameter_blackboard max_speed
   Deleted parameter successfully
   $ ros2 param delete /turtlesim background_r
   Deleting parameter failed: cannot undeclare a statically typed parameter

dump
----

Print all the parameters of a node as a YAML parameter file, which can be
loaded with ``load`` or passed to a node with ``--params-file``:

.. code-block:: console

   $ ros2 param dump /turtlesim
   /turtlesim:
     ros__parameters:
       background_b: 255
       background_g: 86
       background_r: 69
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

A parameter that is declared but not set has no value to write, so it is
listed as a comment after the values and the file still loads:

.. code-block:: console

   $ ros2 param dump /my_node
   /my_node:
     ros__parameters:
       use_sim_time: false
       # not set: my_param

Pass ``--include-unset`` to write such parameters as ``null`` instead. That
output cannot be loaded back.

Redirect the output to save it to a file:

.. code-block:: console

   $ ros2 param dump /turtlesim > turtlesim.yaml

load
----

Set the parameters of a running node from a YAML parameter file:

.. code-block:: console

   $ ros2 param load /turtlesim turtlesim.yaml
   Set parameter background_b successful
   Set parameter background_g successful
   Set parameter background_r successful
   Set parameter holonomic successful
   Set parameter qos_overrides./parameter_events.publisher.depth failed: parameter 'qos_overrides./parameter_events.publisher.depth' cannot be set because it is read-only
   ...
   Set parameter start_type_description_service failed: parameter 'start_type_description_service' cannot be set because it is read-only
   Set parameter use_sim_time successful

Read-only parameters, such as the ones saved by ``dump``, cannot be changed
at runtime and are reported as failed; the other parameters are set.

``load`` only uses the entries of the file for this node and the ``/**``
wildcard, which applies to every node:

.. code-block:: console

   $ cat blue.yaml
   /**:
     ros__parameters:
       background_b: 255
   $ ros2 param load /turtlesim blue.yaml
   Set parameter background_b successful

``--no-use-wildcard`` ignores the ``/**`` entries:

.. code-block:: console

   $ ros2 param load /turtlesim blue.yaml --no-use-wildcard
   Param file does not contain any valid parameters
