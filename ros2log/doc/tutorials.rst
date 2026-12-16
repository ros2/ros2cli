Tutorials
=========

Silencing a node while it runs
------------------------------

This tutorial watches the log messages of a talker and turns them off and on
again without restarting it.

In a first terminal, run the talker of ``demo_nodes_cpp`` as a component
with the logger services enabled:

.. code-block:: console

   $ ros2 component standalone demo_nodes_cpp demo_nodes_cpp::Talker -e enable_logger_service:=true

In a second terminal, check that its log level can be changed, and watch its
messages:

.. code-block:: console

   $ ros2 log list
   /talker

   $ ros2 log get talker
   UNSET

   $ ros2 log watch --logger talker
   [1796945613.321477] [INFO] [talker] : Publishing: 'Hello World: 1'
   [1796945614.321391] [INFO] [talker] : Publishing: 'Hello World: 2'
   [1796945615.321332] [INFO] [talker] : Publishing: 'Hello World: 3'

In a third terminal, raise the level of the talker to ``WARN``.
Its messages are ``INFO``, so they stop:

.. code-block:: console

   $ ros2 log set talker WARN
   Set logger level successful

   $ ros2 log get talker
   WARN

A few seconds later, go back to the default level:

.. code-block:: console

   $ ros2 log set talker UNSET
   Set logger level successful

The second terminal shows the gap, while the talker kept publishing:

.. code-block:: console

   [1796945618.321326] [INFO] [talker] : Publishing: 'Hello World: 6'
   [1796945619.321363] [INFO] [talker] : Publishing: 'Hello World: 7'
   [1796945625.321502] [INFO] [talker] : Publishing: 'Hello World: 13'
   [1796945626.321377] [INFO] [talker] : Publishing: 'Hello World: 14'

Stop ``watch`` and the talker with ``Ctrl-C``.

Watching only what matters
--------------------------

``watch`` shows the messages of every node.
Its filters can be combined; for example, to only see the warnings and
errors of one node, without the timestamps:

.. code-block:: console

   $ ros2 log watch --logger talker --level WARN --no-timestamp

To find some messages in all the nodes, filter their text with a regular
expression, here the messages of the talker with a count ending in 5:

.. code-block:: console

   $ ros2 log watch --regex "World: [0-9]*5'"
   [1796945527.363205] [INFO] [talker] : Publishing: 'Hello World: 25'

To save the messages to a file, redirect the output; the levels are not
colored when the output is not a terminal:

.. code-block:: console

   $ ros2 log watch > log.txt
