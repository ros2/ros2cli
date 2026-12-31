Tutorials
=========

Finding why a listener receives nothing
---------------------------------------

This tutorial uses ``ros2 doctor`` to find why a listener does not receive
the messages of a publisher on the same topic.

In a first terminal, run the listener of ``demo_nodes_cpp``:

.. code-block:: console

   $ ros2 run demo_nodes_cpp listener

In a second terminal, publish on ``/chatter`` with a best effort QoS:

.. code-block:: console

   $ ros2 topic pub /chatter example_interfaces/msg/String "{data: Hello}" --qos-reliability best_effort

The listener prints no message.
In a third terminal, run the checks:

.. code-block:: console

   $ ros2 doctor --exclude-packages
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/qos_compatibility.py: 51: UserWarning: ERROR: QoS compatibility error found on topic '/chatter': Best effort publisher and reliable subscription;

   1/7 check(s) failed

   Failed modules: middleware

The ``middleware`` check failed.
Add ``--report-failed`` to see which nodes are involved:

.. code-block:: console

   $ ros2 doctor --exclude-packages --report-failed
   /opt/ros/rolling/lib/python3.12/site-packages/ros2doctor/api/qos_compatibility.py: 51: UserWarning: ERROR: QoS compatibility error found on topic '/chatter': Best effort publisher and reliable subscription;

   1/7 check(s) failed

   Failed modules: middleware

      QOS COMPATIBILITY LIST
   topic [type]            : /chatter [example_interfaces/msg/String]
   publisher node          : _ros2cli_3074235
   subscriber node         : listener
   compatibility status    : ERROR: Best effort publisher and reliable subscription;

      RMW MIDDLEWARE
   middleware name    : rmw_fastrtps_cpp

The listener asks for reliable messages, and ``ros2 topic pub`` (the
``_ros2cli_...`` node) only offers best effort.
Stop ``ros2 topic pub`` with ``Ctrl-C`` and run it again with the default
QoS, which is reliable:

.. code-block:: console

   $ ros2 topic pub /chatter example_interfaces/msg/String "{data: Hello}"

The listener now prints the messages:

.. code-block:: console

   [INFO] [1796987966.267097195] [listener]: I heard: [Hello]
   [INFO] [1796987967.266926440] [listener]: I heard: [Hello]

And the checks pass:

.. code-block:: console

   $ ros2 doctor --exclude-packages

   All 7 checks passed

Stop the publisher and the listener with ``Ctrl-C``.

Checking that two hosts can talk
--------------------------------

This tutorial checks that two hosts, ``robot1`` and ``robot2``, on the same
network can communicate.

On ``robot1``, run:

.. code-block:: console

   $ ros2 doctor hello

On ``robot2``, run the same command:

.. code-block:: console

   $ ros2 doctor hello

Every second, each host prints the messages it received from the other one,
over the ROS topic (``Subscribed from``) and over UDP multicast
(``Received from``).
On ``robot1``:

.. code-block:: console

   MULTIMACHINE COMMUNICATION SUMMARY
   Topic: /canyouhearme, Published Msg Count: 10
   Subscribed from:
                   Hostname             Msg Count /1.0s
                   robot2               10
   Multicast Group/Port: 225.0.0.1/49150, Sent Msg Count: 10
   Received from:
                   Hostname             Msg Count /1.0s
                   robot2               10
   ------------------------------------------------------------

Both hosts receive each other over both, so they can communicate.
Stop both with ``Ctrl-C``.

Now set a different domain on ``robot2`` and run ``hello`` again on both
hosts:

.. code-block:: console

   $ ROS_DOMAIN_ID=1 ros2 doctor hello

``robot1`` still receives ``robot2`` over multicast, but no longer over the
ROS topic:

.. code-block:: console

   MULTIMACHINE COMMUNICATION SUMMARY
   Topic: /canyouhearme, Published Msg Count: 10
   Subscribed from:
                   Hostname             Msg Count /1.0s
   Multicast Group/Port: 225.0.0.1/49150, Sent Msg Count: 10
   Received from:
                   Hostname             Msg Count /1.0s
                   robot2               10
   ------------------------------------------------------------

The network works, and the problem is in the ROS configuration: here, the
two hosts are in different domains.
If a host is missing from both lists, look at the network instead, for
example at a firewall that blocks UDP or a network that does not forward
multicast.

Stop both with ``Ctrl-C``.

Sharing a report
----------------

When asking for help, attach the report of the system to the question.
Save it to a file:

.. code-block:: console

   $ ros2 doctor --report > report.txt

The report contains the addresses of the machine, the environment variables
of ROS and the names of the nodes, topics and services that are running.
Review the file, and remove what should not be shared, before attaching it.

Adding your own check
---------------------

``ros2 doctor`` loads its checks and reports from the
``ros2doctor.checks`` and ``ros2doctor.report`` entry points, so any Python
package can add new ones.
This tutorial adds a check that warns when ``ROS_DOMAIN_ID`` is not set,
and a report that prints the domain.

Create a package in the ``src`` directory of a workspace:

.. code-block:: console

   $ ros2 pkg create my_doctor_checks --build-type ament_python --license Apache-2.0 --dependencies ros2doctor

Write the check and the report in ``my_doctor_checks/my_doctor_checks/domain.py``.
A check returns a ``Result`` with the number of errors and warnings it
found, and a report returns a ``Report`` with a list of names and values.
Both return the same category, ``domain``, so that ``--report-failed``
prints the report when the check fails:

.. code-block:: python

   import os

   from ros2doctor.api import DoctorCheck
   from ros2doctor.api import DoctorReport
   from ros2doctor.api import Report
   from ros2doctor.api import Result
   from ros2doctor.api.format import doctor_warn


   class DomainIdCheck(DoctorCheck):
       """Warn when ROS_DOMAIN_ID is not set."""

       def category(self):
           return 'domain'

       def check(self):
           result = Result()
           if 'ROS_DOMAIN_ID' not in os.environ:
               doctor_warn('ROS_DOMAIN_ID is not set, the default domain 0 is used.')
               result.add_warning()
           return result


   class DomainIdReport(DoctorReport):
       """Report the ROS domain."""

       def category(self):
           return 'domain'

       def report(self):
           report = Report('ROS DOMAIN')
           report.add_to_report('domain id', os.environ.get('ROS_DOMAIN_ID', '0 (default)'))
           return report

Register them in the ``entry_points`` of ``setup.py``:

.. code-block:: python

   entry_points={
       'ros2doctor.checks': [
           'DomainIdCheck = my_doctor_checks.domain:DomainIdCheck',
       ],
       'ros2doctor.report': [
           'DomainIdReport = my_doctor_checks.domain:DomainIdReport',
       ],
   },

Build the workspace and source it:

.. code-block:: console

   $ colcon build --packages-select my_doctor_checks
   $ source install/setup.bash

The new check runs with the others, so there are now eight checks:

.. code-block:: console

   $ ros2 doctor --exclude-packages

   All 8 checks passed

Without ``ROS_DOMAIN_ID``, the check warns, and with ``--include-warnings``
and ``--report-failed`` it fails and prints its report:

.. code-block:: console

   $ unset ROS_DOMAIN_ID
   $ ros2 doctor --exclude-packages --include-warnings --report-failed
   install/my_doctor_checks/lib/python3.12/site-packages/my_doctor_checks/domain.py: 19: UserWarning: ROS_DOMAIN_ID is not set, the default domain 0 is used.

   1/8 check(s) failed

   Failed modules: domain

      ROS DOMAIN
   domain id    : 0 (default)

The report is also part of ``ros2 doctor --report``.
