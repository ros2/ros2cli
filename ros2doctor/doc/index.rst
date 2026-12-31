ros2doctor
==========

``ros2doctor`` provides the ``ros2 doctor`` command (and its alias
``ros2 wtf``), used to look for common problems in a ROS 2 setup and in a
running ROS system, and to print a report of the setup to share when asking
for help.

.. toctree::
   :maxdepth: 2

   usage
   tutorials
   API reference <modules>

Commands
--------

``ros2 doctor``
   Run all checks and print how many failed.

``ros2 doctor --report``
   Print a report of the platform, network, middleware, environment,
   packages and of the topics, services and actions of the running system.

``ros2 doctor --report-failed``
   Run all checks and print the reports of the checks that failed.

``ros2 doctor hello``
   Check that several hosts can talk to each other, over a ROS topic and over
   UDP multicast.

``ros2 wtf`` takes the same options and verbs as ``ros2 doctor``.

See :doc:`usage` for the options and :doc:`tutorials` for step-by-step
examples.

How it works
------------

.. image:: images/doctor.png
   :alt: ros2 doctor runs all checks and prints a summary; a check fails when it finds an error, or a warning with --include-warnings; --report-failed prints the reports of the failed categories; --report prints all reports

``ros2 doctor`` is made of *checks* and *reports*, both loaded from Python
entry points:

* A **check** (``ros2doctor.checks``) looks for problems.
  It prints a warning or an error for each problem it finds.
  A check fails when it finds an error; with ``--include-warnings`` it also
  fails when it finds a warning.
* A **report** (``ros2doctor.report``) collects information, such as the
  network interfaces or the list of topics, and only prints it.

Each check and each report belongs to a *category*.
``--report-failed`` uses the categories to print only the reports related to
the checks that failed.

Checks
------

``platform``
   ``ROS_DISTRO`` is set and is a distribution of the rosdistro index.
   Warns when the distribution is a prerelease or has reached its end of
   life.

``network``
   The machine has a loopback interface (error otherwise), an interface that
   is not loopback, and an interface with multicast (warnings otherwise).

``environment``
   ``ROS_DOMAIN_ID`` and ``ROS_AUTOMATIC_DISCOVERY_RANGE`` are valid (errors
   otherwise).
   Warns when the discovery settings hide other nodes.

``daemon``
   Warns when the ``ros2`` daemon does not know a node that ``ros2 doctor``
   discovers itself.
   This happens if the daemon started with different settings.

``topic``
   All the nodes that use a topic use the same version of the same type (error
   otherwise).
   Warns about topics with publishers and no subscribers, or with subscribers
   and no publishers.
   ``/rosout`` and ``/parameter_events`` are ignored.

``middleware``
   The QoS of every publisher and subscription of each topic are compatible.
   An incompatible pair, such as a best effort publisher and a reliable
   subscription, is an error.

``package``
   Warns about installed packages that are older than the version released
   in the rosdistro index.

The ``platform`` and ``package`` checks download the rosdistro index, so
they need access to the internet.
The ``daemon``, ``topic`` and ``middleware`` checks look at the running system in the
current ``ROS_DOMAIN_ID``.

Reports
-------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Report
     - Content
   * - ``PLATFORM INFORMATION``
     - Operating system, release and processor.
   * - ``ROS 2 INFORMATION``
     - Distribution name, type and status, and its release platforms.
   * - ``NETWORK CONFIGURATION``
     - Addresses, flags and MTU of each network interface.
   * - ``RMW MIDDLEWARE``
     - The RMW implementation in use.
   * - ``ROS ENVIRONMENT``
     - The ``ROS_*``, ``RCUTILS_*`` and RMW environment variables that are
       set.
   * - ``TOPIC LIST``
     - Publisher and subscriber count of each topic.
   * - ``SERVICE LIST``
     - Server and client count of each service.
   * - ``ACTION LIST``
     - Server and client count of each action.
   * - ``QOS COMPATIBILITY LIST``
     - The QoS compatibility of every publisher and subscription pair.
   * - ``PACKAGE VERSIONS``
     - The installed and the latest released version of each package.

The report contains the addresses of the machine and the names of the nodes,
topics and services, so review it before sharing it.

Testing communication between hosts
-----------------------------------

.. image:: images/hello.png
   :alt: ros2 doctor hello on robot1 and robot2 publish and subscribe to the /canyouhearme topic and send and receive UDP multicast messages; each one counts the messages received from the other host

``ros2 doctor hello`` publishes ``hello, it's me <hostname>`` on a ROS
topic and sends the same text to a UDP multicast group, and at the same time
listens on both.
Run it on every host: each one prints, once per second, how many messages
it received from each of the other hosts.

* If the hosts see each other over multicast but not over the ROS topic,
  the network works and the problem is in the ROS configuration, for example
  a different ``ROS_DOMAIN_ID`` or ``ROS_AUTOMATIC_DISCOVERY_RANGE``.
* If they see each other over neither, the problem is in the network, for
  example a firewall or a network that does not forward multicast.
