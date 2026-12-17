Usage
=====

The examples use ``demo_nodes_cpp`` and ``action_tutorials_cpp`` as the
running system.
Warnings and errors are printed as Python warnings, with the file and line
of the check that found them; the examples show them with the path of a
binary install.

Running the checks
------------------

.. code-block:: console

   $ ros2 doctor [--include-warnings] [--exclude-packages]

``ros2 doctor`` runs all checks, prints the warnings and errors they find,
and then a summary:

.. code-block:: console

   $ ros2 doctor --exclude-packages

   All 4 checks passed

A check only fails when it finds an error.
Warnings are printed, but do not make the check fail.
With a talker running and nobody listening:

.. code-block:: console

   $ ros2 doctor --exclude-packages
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/topic.py: 42: UserWarning: Publisher without subscriber detected on /chatter.

   All 4 checks passed

``--include-warnings`` (``-iw``) makes a check fail also when it finds a
warning:

.. code-block:: console

   $ ros2 doctor --exclude-packages --include-warnings
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/topic.py: 42: UserWarning: Publisher without subscriber detected on /chatter.

   1/4 check(s) failed

   Failed modules: topic

``Failed modules`` lists the categories of the checks that failed.
``ros2 doctor`` exits with status 1 when a check fails, and 0 otherwise, so
it can be used in scripts:

.. code-block:: console

   $ ros2 doctor -ep -iw > /dev/null 2>&1 || echo "something is wrong"
   something is wrong

``--exclude-packages`` (``-ep``) skips the ``package`` check.
That check compares every installed package with the rosdistro index, which
takes a few seconds, needs access to the internet, and prints a warning for
each package with a newer release, so in a workspace built from source it
can print hundreds of lines.

``ros2 wtf`` is an alias of ``ros2 doctor``:

.. code-block:: console

   $ ros2 wtf -ep

   All 4 checks passed

Errors
^^^^^^

Some problems are errors, and make the check fail even without
``--include-warnings``.
For example, a best effort publisher and a reliable subscription on the same
topic never communicate:

.. code-block:: console

   $ ros2 doctor -ep
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/qos_compatibility.py: 51: UserWarning: ERROR: QoS compatibility error found on topic '/scan': Best effort publisher and reliable subscription;

   1/4 check(s) failed

   Failed modules: middleware

Without ``ROS_DISTRO``, the ``platform`` and ``package`` checks fail:

.. code-block:: console

   $ ros2 doctor
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/package.py: 40: UserWarning: ERROR: ROS_DISTRO is not set.
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/package.py: 164: UserWarning: ERROR: distro packages info is not found.
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/platform.py: 39: UserWarning: ERROR: ROS_DISTRO is not set.
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/platform.py: 71: UserWarning: ERROR: Missing rosdistro info. Unable to check platform.

   2/5 check(s) failed

   Failed modules: platform package

A check that cannot run also fails, and the error says why.
For example, without access to the internet:

.. code-block:: console

   $ ros2 doctor
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/__init__.py: 216: UserWarning: ERROR: Fail to call PackageCheck class functions: URLError('<urlopen error [Errno -2] Name or service not known> (https://raw.githubusercontent.com/ros/rosdistro/master/index-v4.yaml)')
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/__init__.py: 216: UserWarning: ERROR: Fail to call PlatformCheck class functions: URLError('<urlopen error [Errno -2] Name or service not known> (https://raw.githubusercontent.com/ros/rosdistro/master/index-v4.yaml)')

   2/5 check(s) failed

   Failed modules: package platform

Printing the reports
--------------------

.. code-block:: console

   $ ros2 doctor --report [--exclude-packages]
   $ ros2 doctor --report-failed [--include-warnings] [--exclude-packages]

``--report`` (``-r``) prints all reports, without running the checks, and
ends with a reminder that the report may contain private data.
``--exclude-packages`` leaves out the ``PACKAGE VERSIONS`` report, which has
one line per installed package.
With the Fibonacci action server of ``action_tutorials_cpp`` running (the
network report is shortened):

.. code-block:: console

   $ ros2 doctor --report --exclude-packages

      ACTION LIST
   action                 : /fibonacci
   action server count    : 1
   action client count    : 0

      ROS ENVIRONMENT
   ROS environment variables        : ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET, ROS_DISTRO=rolling, ROS_DOMAIN_ID=7
   rcutils environment variables    :
   rmw environment variables        :

      NETWORK CONFIGURATION
   inet         : 127.0.0.1
   inet4        : ['127.0.0.1']
   inet6        : ['::1']
   netmask      : 255.0.0.0
   device       : lo
   flags        : UP,LOOPBACK,RUNNING
   mtu          : 65536
   inet         : 192.168.1.10
   inet4        : ['192.168.1.10']
   netmask      : 255.255.255.0
   device       : eth0
   flags        : UP,BROADCAST,RUNNING,MULTICAST
   mtu          : 1500
   broadcast    : 192.168.1.255

      PLATFORM INFORMATION
   system           : Linux
   platform info    : Linux-6.8.0-45-generic-x86_64-with-glibc2.39
   release          : 6.8.0-45-generic
   processor        :

      QOS COMPATIBILITY LIST
   compatibility status    : No publisher/subscriber pairs found

      RMW MIDDLEWARE
   middleware name    : rmw_fastrtps_cpp

      ROS 2 INFORMATION
   distribution name      : rolling
   distribution type      : ros2
   distribution status    : rolling
   release platforms      : {'debian': ['trixie'], 'fedora': ['44', '45'], 'rhel': ['10'], 'ubuntu': ['resolute']}

      SERVICE LIST
   service          : /fibonacci/_action/cancel_goal
   service count    : 1
   client count     : 0
   service          : /fibonacci/_action/get_result
   service count    : 1
   client count     : 0
   service          : /fibonacci/_action/send_goal
   service count    : 1
   client count     : 0
   ...

      TOPIC LIST
   topic               : /fibonacci/_action/feedback
   publisher count     : 1
   subscriber count    : 0
   topic               : /fibonacci/_action/status
   publisher count     : 1
   subscriber count    : 0

   ================================================================================
                                   !!! WARNING !!!
   ================================================================================
   The report includes all ROS 2 endpoint information and system platform information.
   Please review the report before sharing, as it may contain sensitive or private data.
   ================================================================================

``--report-failed`` (``-rf``) runs the checks, and after the summary prints
only the reports of the categories that failed.
It prints nothing more when all checks pass.

.. code-block:: console

   $ ros2 doctor -ep -iw -rf
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/topic.py: 42: UserWarning: Publisher without subscriber detected on /chatter.

   1/4 check(s) failed

   Failed modules: topic

      TOPIC LIST
   topic               : /chatter
   publisher count     : 1
   subscriber count    : 0

``--report`` and ``--report-failed`` cannot be used together.

Testing communication between hosts
-----------------------------------

.. code-block:: console

   $ ros2 doctor hello [-t TOPIC] [-ep N] [-pp N] [--group GROUP] [--port PORT] [--ttl TTL] [-1]

Run it on every host that should communicate, and stop it with ``Ctrl-C``.
Every period, it prints the messages it published and sent, and the
messages it received from each of the other hosts.
Messages from the same host are not counted, so on a single host the lists
are empty:

.. code-block:: console

   $ ros2 doctor hello
   MULTIMACHINE COMMUNICATION SUMMARY
   Topic: /canyouhearme, Published Msg Count: 10
   Subscribed from:
                   Hostname             Msg Count /1.0s
   Multicast Group/Port: 225.0.0.1/49150, Sent Msg Count: 10
   Received from:
                   Hostname             Msg Count /1.0s
   ------------------------------------------------------------

``-t TOPIC``, ``--topic TOPIC``
   ROS topic to publish and subscribe to.
   Default: ``/canyouhearme``.

``-ep N``, ``--emit-period N``
   Seconds between two messages.
   Default: ``0.1``.

``-pp N``, ``--print-period N``
   Seconds between two summaries.
   Default: ``1.0``.

``--group GROUP``
   IPv4 multicast group to send to and listen on.
   Default: ``225.0.0.1``.

``--port PORT``
   UDP port of the multicast group.
   Default: ``49150``.

``--ttl TTL``
   Time to live of the multicast messages, that is, how many routers they
   can cross.
   Default: the one of the system, usually 1.

``-1``, ``--once``
   Send one message, print one summary and exit.

The topic uses the system default QoS of the RMW implementation.
All hosts must use the same topic, group and port, and the same
``ROS_DOMAIN_ID``.

Invalid values are rejected:

.. code-block:: console

   $ ros2 doctor hello --group 10.0.0.1
   usage: ros2 doctor hello [-h] [-t TOPIC] [-ep N] [-pp N] [--group GROUP]
                            [--port PORT] [--ttl TTL] [-1]
   ros2 doctor hello: error: argument --group: value must be an IPv4 multicast address

   $ ros2 doctor hello --emit-period 0
   usage: ros2 doctor hello [-h] [-t TOPIC] [-ep N] [-pp N] [--group GROUP]
                            [--port PORT] [--ttl TTL] [-1]
   ros2 doctor hello: error: argument -ep/--emit-period: value must be a positive float
