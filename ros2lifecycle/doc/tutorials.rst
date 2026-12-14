Tutorials
=========

Bringing up a lifecycle talker
------------------------------

The ``lifecycle`` demo package has a talker that only publishes while it is
``active``, and a listener that prints its messages and its state changes.
This tutorial takes the talker through its states with
``ros2 lifecycle``.

In a first terminal, start the talker:

.. code-block:: console

   $ ros2 run lifecycle lifecycle_talker

In a second terminal, start the listener:

.. code-block:: console

   $ ros2 run lifecycle lifecycle_listener

In a third terminal, find the talker and its state.
A managed node starts ``unconfigured``:

.. code-block:: console

   $ ros2 lifecycle nodes
   /lc_talker

   $ ros2 lifecycle get /lc_talker
   unconfigured [1]

   $ ros2 lifecycle list /lc_talker
   - configure [1]
           Start: unconfigured
           Goal: configuring
   - shutdown [5]
           Start: unconfigured
           Goal: shuttingdown

Configure it:

.. code-block:: console

   $ ros2 lifecycle set /lc_talker configure
   Transitioning successful

   $ ros2 lifecycle get /lc_talker
   inactive [2]

The talker creates its publisher, but does not publish yet:

.. code-block:: console

   [INFO] [1796944363.784943542] [lc_talker]: on_configure() is called.
   [INFO] [1796944364.785116898] [lc_talker]: Lifecycle publisher is currently inactive. Messages are not published.
   [WARN] [1796944364.785170185] [LifecyclePublisher]: Trying to publish message on the topic '/lifecycle_chatter', but the publisher is not activated

Activate it:

.. code-block:: console

   $ ros2 lifecycle set /lc_talker activate
   Transitioning successful

   $ ros2 lifecycle get /lc_talker
   active [3]

Now the listener receives the messages:

.. code-block:: console

   [INFO] [1796944367.913048845] [lc_listener]: notify callback: Transition from state inactive to activating
   [INFO] [1796944369.913279738] [lc_listener]: notify callback: Transition from state activating to active
   [INFO] [1796944369.913504329] [lc_listener]: data_callback: Lifecycle HelloWorld #5
   [INFO] [1796944370.785409573] [lc_listener]: data_callback: Lifecycle HelloWorld #6

Deactivate it, and the messages stop again.
Then shut it down:

.. code-block:: console

   $ ros2 lifecycle set /lc_talker deactivate
   Transitioning successful

   $ ros2 lifecycle set /lc_talker shutdown
   Transitioning successful

   $ ros2 lifecycle get /lc_talker
   finalized [4]

The listener shows each state the talker went through:

.. code-block:: console

   [INFO] [1796944374.993508240] [lc_listener]: notify callback: Transition from state active to deactivating
   [INFO] [1796944374.993603245] [lc_listener]: notify callback: Transition from state deactivating to inactive
   [INFO] [1796944377.363410145] [lc_listener]: notify callback: Transition from state inactive to shuttingdown
   [INFO] [1796944377.363658985] [lc_listener]: notify callback: Transition from state shuttingdown to finalized

A ``finalized`` node has no transitions left: stop it with ``Ctrl-C`` in the
first terminal.
