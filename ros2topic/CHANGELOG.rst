^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2topic
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.44.0 (2026-12-23)
-------------------
* Fix filter, array fields and CSV message info in ros2 topic echo (`#1407 <https://github.com/ros2/ros2cli/issues/1407>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add rosdoc2 documentation for ros2topic (`#1406 <https://github.com/ros2/ros2cli/issues/1406>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add --timeout alias to ros2 topic pub (`#1346 <https://github.com/ros2/ros2cli/issues/1346>`_)
* Move Audrow Nash from maintainer to author (`#1471 <https://github.com/ros2/ros2cli/issues/1471>`_)
* Keep the ros2 daemon log messages out of /rosout (`#1452 <https://github.com/ros2/ros2cli/issues/1452>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add acceptable buffer backends option to topic delay (`#1369 <https://github.com/ros2/ros2cli/issues/1369>`_)
  Co-authored-by: Oliver Schumann <oliver.schumann@uni-ulm.de>
* Contributors: Alejandro Hernández Cordero, Audrow Nash, Dominik, Ranjan Mishra

0.43.0 (2026-12-09)
-------------------
* Make the ros2topic tests faster (`#1396 <https://github.com/ros2/ros2cli/issues/1396>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Fix flaky ros2topic echo tests due to lost-message reports (`#1383 <https://github.com/ros2/ros2cli/issues/1383>`_)
  With Fast DDS, publishers created with `qos_profile_system_default`,
  like the ones in the repeater and controller fixtures, are transient
  local with a history depth of 1. Since `ros2 topic echo` matches their
  durability, it gets a lost-message event for the historical sample if
  the fixture publishes again before that sample is delivered. It then
  prints "A message was lost!!!" before the expected output, which fails
  the strict match. `test_topic_echo_field_invalid` and
  `test_topic_echo_multi_fields_invalid` don't retry on failure, so they
  fail in CI when this happens.
  None of these tests check lost-message reporting, so pass
  `--no-lost-messages` to all `ros2 topic echo` calls, like
  `test_echo_pub.py` already does.
* Remove deprecated QoS functions from ros2topic.api (`#1374 <https://github.com/ros2/ros2cli/issues/1374>`_)
  `qos_profile_from_short_keys()`, `profile_configure_short_keys()`,
  `add_qos_arguments()`, and `choose_qos()` were moved to `ros2cli.qos`
  in https://github.com/ros2/ros2cli/pull/1053 (Lyrical), with deprecated
  wrappers left in `ros2topic.api`. Remove these wrappers.
* Use EventsExecutor in ros2 topic hz (`#1365 <https://github.com/ros2/ros2cli/issues/1365>`_)
  ros2 topic hz subscribes with raw=True, so its cost is dominated by
  per-message dispatch in the default SingleThreadedExecutor, which caps
  the observable rate at roughly 5 kHz and makes hz under-report faster
  topics. Spinning with the EventsExecutor removes that ceiling: a 20 kHz
  topic now reads ~19 kHz instead of ~4.9 kHz, with lower CPU use.
* Add acceptable buffer backends option to topic hz (`#1355 <https://github.com/ros2/ros2cli/issues/1355>`_)
* Fix ros2 topic hz crash when a topic type cannot be resolved (`#1360 <https://github.com/ros2/ros2cli/issues/1360>`_)
  The cleanup loop used the leftover `topic` loop variable with
  `while topic in topics_to_be_removed`, so removing it once and then
  re-checking raised `ValueError: list.remove(x): x not in list`. If
  the unresolved topic was not the last one, it was not removed at all.
  Iterate over `topics_to_be_removed` instead.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Accept CDR encapsulation padding bits in test_echo_raw (`#1353 <https://github.com/ros2/ros2cli/issues/1353>`_)
  The two least significant bits of the CDR encapsulation options field
  may encode the number of trailing padding bytes (DDS-XTypes).
  rmw_connextdds sets them (0x0002 for a std_msgs/String 'hello'), so
  accept 0-3 in that position instead of requiring 0x0000.
  Fixes `#1352 <https://github.com/ros2/ros2cli/issues/1352>`_
* Contributors: Ayman El Balaa, CY Chen, Chris Lalancette, Christophe Bedard, Maurice Alexander Purnawan, Michael Carroll

0.42.2 (2026-11-03)
-------------------
* Fix typo in subscriber timeout message (`#1347 <https://github.com/ros2/ros2cli//issues/1347>`_)
* Contributors: VIVIYAN PRINCE P

0.42.1 (2026-10-23)
-------------------
* Make ros2 topic delay precision configurable (`#1273 <https://github.com/ros2/ros2cli//issues/1273>`_)
* Fixes `#1306 <https://github.com/ros2/ros2cli//issues/1306>`_ (`#1317 <https://github.com/ros2/ros2cli//issues/1317>`_)
* Add --count alias to list, find and nodes verbs (`#1312 <https://github.com/ros2/ros2cli//issues/1312>`_)
* Remove unused main args from test fixtures (`#1299 <https://github.com/ros2/ros2cli//issues/1299>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#1297 <https://github.com/ros2/ros2cli//issues/1297>`_)
* Contributors: Danil Belov, Elan Hasson, Michael Carroll, Sruthika R, Sylvester Kaczmarek

0.42.0 (2026-09-01)
-------------------

0.41.1 (2026-07-15)
-------------------
* Add unit tests for sub-command tab completers (`#1227 <https://github.com/ros2/ros2cli//issues/1227>`_)
* Contributors: MzKyle

0.41.0 (2026-05-06)
-------------------

0.40.7 (2026-04-30)
-------------------
* Improve test isolation and suppress Connext license noise (`#1225 <https://github.com/ros2/ros2cli/issues/1225>`_)
* Contributors: Michael Carroll

0.40.5 (2026-03-07)
-------------------
* Add fzf-based interactive selection to ros2cli commands (`#1151 <https://github.com/ros2/ros2cli//issues/1151>`_)
* Contributors: Tony Najjar

0.40.4 (2026-01-07)
-------------------
* add "--all/-a" option to "ros2 topic bw" with screen refresh. (`#1130 <https://github.com/ros2/ros2cli/issues/1130>`_)
* Contributors: nomumu

0.40.3 (2025-12-09)
-------------------
* return explicitly from internal functions. (`#1128 <https://github.com/ros2/ros2cli/issues/1128>`_)
* support multiple topics for "ros2 topic bw". (`#1124 <https://github.com/ros2/ros2cli/issues/1124>`_)
* add "--all/-a" option to "ros2 topic hz" with screen refresh. (`#1122 <https://github.com/ros2/ros2cli/issues/1122>`_)
* Contributors: Tomoya Fujita

0.40.2 (2025-11-18)
-------------------

0.40.1 (2025-09-11)
-------------------
* Fujitatomoya/clearup isolated ros2daemon (`#1098 <https://github.com/ros2/ros2cli/issues/1098>`_)
* wait for the publisher before test command is executed. (`#1094 <https://github.com/ros2/ros2cli/issues/1094>`_)
* Enable test isolation on a few remaining ros2topic tests (`#1087 <https://github.com/ros2/ros2cli/issues/1087>`_)
* Restore environment variables after launch tests (`#1086 <https://github.com/ros2/ros2cli/issues/1086>`_)
* Contributors: Scott K Logan, Tomoya Fujita

0.40.0 (2025-07-29)
-------------------
* Use rmw_test_fixture to isolate ros2cli tests (`#1062 <https://github.com/ros2/ros2cli/issues/1062>`_)
* fix setuptools deprecations (`#1066 <https://github.com/ros2/ros2cli/issues/1066>`_)
* Contributors: Scott K Logan, mosfet80

0.39.2 (2025-07-01)
-------------------
* Make sure to install py.typed files (`#1058 <https://github.com/ros2/ros2cli/issues/1058>`_)
* Contributors: Christophe Bedard

0.39.1 (2025-06-19)
-------------------
* Export Typing information (`#1041 <https://github.com/ros2/ros2cli/issues/1041>`_)
* move QoS methods from ros2topic.api to ros2cli.qos. (`#1053 <https://github.com/ros2/ros2cli/issues/1053>`_)
* Contributors: Michael Carlstrom, Tomoya Fujita

0.39.0 (2025-04-25)
-------------------

0.38.0 (2025-04-25)
-------------------
* Custom Completion Finder for fetching topic prototype (`#995 <https://github.com/ros2/ros2cli/issues/995>`_)
* Documented now and auto keywords (`#1008 <https://github.com/ros2/ros2cli/issues/1008>`_)
* Conditional deserialization of message for `ros2 topic hz` (`#1005 <https://github.com/ros2/ros2cli/issues/1005>`_)
* Enable `ros2 topic echo` with entries of array fields (`#996 <https://github.com/ros2/ros2cli/issues/996>`_)
* Allow zenoh tests to run with multicast (`#992 <https://github.com/ros2/ros2cli/issues/992>`_)
* Adapt tests to Zenoh (`#988 <https://github.com/ros2/ros2cli/issues/988>`_)
* Adjust topic hz and bw command description (`#987 <https://github.com/ros2/ros2cli/issues/987>`_)
* Add support for topic QOS for ros2topic bw, delay and hz (`#935 <https://github.com/ros2/ros2cli/issues/935>`_)
* Start the simulation from 1 second for the test (`#975 <https://github.com/ros2/ros2cli/issues/975>`_)
* Support QoS options for `ros2 service call` (`#966 <https://github.com/ros2/ros2cli/issues/966>`_)
* Support ros2 topic pub yaml file input (`#925 <https://github.com/ros2/ros2cli/issues/925>`_)
* Contributors: Alejandro Hernández Cordero, Anthony Welte, Fabian Thomsen, Florencia, Kostubh Khandelwal, Leander Stephen D'Souza, Martin Pecka, Michael Carroll, Tomoya Fujita

0.37.0 (2025-02-02)
-------------------
* support multiple fields in ros2topic echo (`#964 <https://github.com/ros2/ros2cli/issues/964>`_)
* Contributors: SangtaekLee

0.36.1 (2024-12-20)
-------------------

0.36.0 (2024-11-20)
-------------------
* NodeStrategy supports node name argument. (`#941 <https://github.com/ros2/ros2cli/issues/941>`_)
* feat(echo --clear): add --clear option to echo (`#819 <https://github.com/ros2/ros2cli/issues/819>`_)
* Contributors: Guillaume Beuzeboc, Tomoya Fujita

0.35.0 (2024-10-03)
-------------------
* Support multiple topics via ros2 topic hz. (`#929 <https://github.com/ros2/ros2cli/issues/929>`_)
* Remove TODO for OpenSplice DDS issue. (`#928 <https://github.com/ros2/ros2cli/issues/928>`_)
* Contributors: Tomoya Fujita

0.34.1 (2024-07-29)
-------------------
* Switch to using rclpy.init context manager. (`#918 <https://github.com/ros2/ros2cli/issues/918>`_)
* Contributors: Chris Lalancette

0.34.0 (2024-06-17)
-------------------

0.33.0 (2024-04-26)
-------------------

0.32.0 (2024-04-16)
-------------------

0.31.2 (2024-03-27)
-------------------

0.31.1 (2024-02-07)
-------------------
* Remove parentheses from assert statement. (`#878 <https://github.com/ros2/ros2cli/issues/878>`_)
* Contributors: Chris Lalancette

0.31.0 (2024-01-24)
-------------------

0.30.1 (2023-12-26)
-------------------

0.30.0 (2023-11-06)
-------------------

0.29.1 (2023-10-04)
-------------------

0.29.0 (2023-08-21)
-------------------
* Load a message/request/goal from standard input (`#844 <https://github.com/ros2/ros2cli/issues/844>`_)
* Contributors: ymd-stella

0.28.0 (2023-07-11)
-------------------
* Add marshalling functions for rclpy.type_hash.TypeHash (rep2011) (`#816 <https://github.com/ros2/ros2cli/issues/816>`_)
* Contributors: Hans-Joachim Krauch

0.27.0 (2023-06-07)
-------------------
* [service introspection] ros2 service echo (`#745 <https://github.com/ros2/ros2cli/issues/745>`_)
* Contributors: Brian

0.26.1 (2023-05-11)
-------------------

0.26.0 (2023-04-28)
-------------------

0.25.0 (2023-04-18)
-------------------
* remove deprecated options (`#824 <https://github.com/ros2/ros2cli/issues/824>`_)
* Make all of the dependencies in pure Python packages exec_depend. (`#823 <https://github.com/ros2/ros2cli/issues/823>`_)
* Contributors: Chris Lalancette, Tomoya Fujita

0.24.1 (2023-04-12)
-------------------
* Expect type hash cli output in test (`#822 <https://github.com/ros2/ros2cli/issues/822>`_)
* Contributors: Emerson Knapp

0.24.0 (2023-04-11)
-------------------
* Fix the type annotation in pub.py. (`#814 <https://github.com/ros2/ros2cli/issues/814>`_)
* Switch to using new event_handler instead of qos_event. (`#787 <https://github.com/ros2/ros2cli/issues/787>`_)
* Contributors: Chris Lalancette

0.23.0 (2023-03-02)
-------------------
* avoid flaky test that subscriber might not receive the message (`#810 <https://github.com/ros2/ros2cli/issues/810>`_)
* Adds a `--max-wait-time` option to `ros2 topic pub`  (`#800 <https://github.com/ros2/ros2cli/issues/800>`_)
* Contributors: Arjo Chakravarty, Chen Lihui

0.22.0 (2023-02-14)
-------------------
* Fix some flake8 warnings related to style. (`#805 <https://github.com/ros2/ros2cli/issues/805>`_)
* Adds a timeout feature to rostopic echo (`#792 <https://github.com/ros2/ros2cli/issues/792>`_)
* Refactor common types (`#791 <https://github.com/ros2/ros2cli/issues/791>`_)
* Allow configuring liveliness in ros2 topic echo and pub (`#788 <https://github.com/ros2/ros2cli/issues/788>`_)
* Extend timeout to shutdown the command line process. (`#783 <https://github.com/ros2/ros2cli/issues/783>`_)
* [rolling] Update maintainers - 2022-11-07 (`#776 <https://github.com/ros2/ros2cli/issues/776>`_)
* a couple of typo fixes. (`#774 <https://github.com/ros2/ros2cli/issues/774>`_)
* Contributors: Arjo Chakravarty, Audrow Nash, Chris Lalancette, Ivan Santiago Paunovic, Tomoya Fujita

0.21.0 (2022-11-02)
-------------------
* Add support use_sim_time for ros2 topic hz/bw/pub. (`#754 <https://github.com/ros2/ros2cli/issues/754>`_)
* Use set_message_fields from rosidl_runtime_py (`#761 <https://github.com/ros2/ros2cli/issues/761>`_)
* Contributors: Esteve Fernandez, Lei Liu

0.20.0 (2022-09-13)
-------------------
* Expand auto to the current time when passed to a Header field (`#749 <https://github.com/ros2/ros2cli/issues/749>`_)
* Add verbose option to echo that also prints the associated message info (`#707 <https://github.com/ros2/ros2cli/issues/707>`_)
* Contributors: Esteve Fernandez, Ivan Santiago Paunovic

0.19.0 (2022-04-29)
-------------------
* update docs for bandwidth functions. (`#709 <https://github.com/ros2/ros2cli/issues/709>`_)
* Split the bandwidth functions into a get and print. (`#708 <https://github.com/ros2/ros2cli/issues/708>`_)
* Contributors: Chris Lalancette, Tomoya Fujita

0.18.3 (2022-04-08)
-------------------

0.18.2 (2022-03-30)
-------------------
* Add timeout to kill hanging tests (`#701 <https://github.com/ros2/ros2cli/issues/701>`_)
* Contributors: Audrow Nash

0.18.1 (2022-03-28)
-------------------
* Add yaml dump flow style. (`#698 <https://github.com/ros2/ros2cli/issues/698>`_)
* Contributors: Tomoya Fujita

0.18.0 (2022-03-01)
-------------------
* support ros2topic echo once option. (`#695 <https://github.com/ros2/ros2cli/issues/695>`_)
* Fix special case for fastrtps incompatible QoS. (`#694 <https://github.com/ros2/ros2cli/issues/694>`_)
* Contributors: Chris Lalancette, Tomoya Fujita

0.17.1 (2022-01-25)
-------------------

0.17.0 (2022-01-25)
-------------------

0.16.1 (2022-01-14)
-------------------

0.16.0 (2022-01-14)
-------------------
* Depend on launch packages instead of ros_testing to avoid circular dependency (`#685 <https://github.com/ros2/ros2cli/issues/685>`_)
* Add QoS history and depth information if available. (`#678 <https://github.com/ros2/ros2cli/issues/678>`_)
* Cleanup mislabeled BSD license (`#447 <https://github.com/ros2/ros2cli/issues/447>`_)
* Contributors: Shane Loretz, Tomoya Fujita, Tully Foote

0.15.0 (2021-11-18)
-------------------
* Update maintainers to Aditya Pande, Audrow Nash, and Michael Jeronimo (`#673 <https://github.com/ros2/ros2cli/issues/673>`_)
* Updated maintainers (`#670 <https://github.com/ros2/ros2cli/issues/670>`_)
* Update lost messages test case (`#669 <https://github.com/ros2/ros2cli/issues/669>`_)
* Implementation of message filtering for ros2 (`#654 <https://github.com/ros2/ros2cli/issues/654>`_)
* Change default QoSProfile for pub (`#653 <https://github.com/ros2/ros2cli/issues/653>`_)
* Add option in ros2 topic pub to wait for N matching subscriptions, use N=1 by default when combined with --times (`#642 <https://github.com/ros2/ros2cli/issues/642>`_)
* `ros2 topic pub` starts publishing right away. (`#626 <https://github.com/ros2/ros2cli/issues/626>`_)
* Fix Topic Info Test with "Infinite" printing (`#616 <https://github.com/ros2/ros2cli/issues/616>`_)
* Add changelogs (`#635 <https://github.com/ros2/ros2cli/issues/635>`_)
* QoS autodetection (`#613 <https://github.com/ros2/ros2cli/issues/613>`_)
* Make Lost Messages option ON by default (`#633 <https://github.com/ros2/ros2cli/issues/633>`_)
* Contributors: Aditya Pande, Audrow Nash, Emerson Knapp, Gonzo, Ivan Santiago Paunovic, Jorge Perez, Tomoya Fujita, matthews-jca

0.14.0 (2021-04-26)
-------------------

0.13.0 (2021-04-06)
-------------------
* Add verbose info for topic list. (`#351 <https://github.com/ros2/ros2cli/issues/351>`_)
* Contributors: ChenYing Kuo

0.12.0 (2021-03-02)
-------------------
* Remove maintainer. (`#597 <https://github.com/ros2/ros2cli/issues/597>`_)
* Add option to support use_sim_time. (`#581 <https://github.com/ros2/ros2cli/issues/581>`_)
* Add Audrow as a maintainer. (`#591 <https://github.com/ros2/ros2cli/issues/591>`_)
* Contributors: Audrow Nash, Claire Wang, Tomoya Fujita

0.11.0 (2021-01-25)
-------------------

0.10.1 (2020-12-08)
-------------------
* Add filter option to ros2topic . (`#575 <https://github.com/ros2/ros2cli/issues/575>`_)
* Contributors: Jacob Perron

0.10.0 (2020-11-02)
-------------------
* Update deprecated qos policy value names. (`#571 <https://github.com/ros2/ros2cli/issues/571>`_)
* Update maintainers. (`#568 <https://github.com/ros2/ros2cli/issues/568>`_)
* Fix the test to use the topic name. (`#566 <https://github.com/ros2/ros2cli/issues/566>`_)
* Improve the error message for invalid message types. (`#558 <https://github.com/ros2/ros2cli/issues/558>`_)
* Use reliable QoS for ros2topic tests. (`#555 <https://github.com/ros2/ros2cli/issues/555>`_)
* Add option to echo serialized messages. (`#470 <https://github.com/ros2/ros2cli/issues/470>`_)
* Enable --no-daemon flag for some cli tools. (`#514 <https://github.com/ros2/ros2cli/issues/514>`_)
* Use transient_local and longer keep-alive for pub tests. (`#546 <https://github.com/ros2/ros2cli/issues/546>`_)
* Add --keep-alive option to 'topic pub'. (`#544 <https://github.com/ros2/ros2cli/issues/544>`_)
* Add option to ros2 topic echo to report lost messages. (`#542 <https://github.com/ros2/ros2cli/issues/542>`_)
* Support QoS Depth and History via ros2 topic pub/echo. (`#528 <https://github.com/ros2/ros2cli/issues/528>`_)
* Contributors: Chris Lalancette, Claire Wang, Dereck Wonnacott, Dirk Thomas, Ivan Santiago Paunovic, Jacob Perron, Scott K Logan, tomoya

0.9.5 (2020-06-01)
------------------
* Guard against passing None to rclpy subscriber. (`#520 <https://github.com/ros2/ros2cli/issues/520>`_)
  * Guard against passing None to rclpy subscriber
  Fixes `#519 <https://github.com/ros2/ros2cli/issues/519>`_
  * Add regression test
* Contributors: Jacob Perron

0.9.4 (2020-05-26)
------------------
* Use consistent quotes in help messages. (`#517 <https://github.com/ros2/ros2cli/issues/517>`_)
  Using single quotes inside double quotes is consistent with the other CLI help messages.
* Fix typo in `ros2 topic delay` help. (`#510 <https://github.com/ros2/ros2cli/issues/510>`_)
* Contributors: Audrow Nash, Jacob Perron

0.9.3 (2020-05-13)
------------------
* Make CLI more robust to discovery latency. (`#494 <https://github.com/ros2/ros2cli/issues/494>`_)
* Contributors: Michel Hidalgo

0.9.2 (2020-05-08)
------------------

0.9.1 (2020-05-06)
------------------
* Fix expectation of "Incompatible QoS" messages in unit test. (`#496 <https://github.com/ros2/ros2cli/issues/496>`_)
* Contributors: Miaofei Mei

0.9.0 (2020-04-29)
------------------
* Implement times for ros2 topic pub. (`#491 <https://github.com/ros2/ros2cli/issues/491>`_)
  * Implement times for ros2 topic pub
* Stop using 'node_name' and 'node_namespace' in tests. (`#498 <https://github.com/ros2/ros2cli/issues/498>`_)
  They are both deprecated, and print warnings in CI like:
  Warning: The parameter 'node_name' is deprecated, use 'name' instead
* [ros2topic bw] Monotonic clock, units, fstring. (`#455 <https://github.com/ros2/ros2cli/issues/455>`_)
  * Use monotonic clock to avoid system time jumps
  * Fix units on message sizes
  * Make bw message easier to understand
  * Use f strings
  * Add back []
  * Update BW test regex
* Replace deprecated launch_ros usage. (`#487 <https://github.com/ros2/ros2cli/issues/487>`_)
  The Node parameter 'node_executable' has been deprecated and replaced
  with the parameter 'executable'.
* Skip CLI tests on Windows until we resolve the blocking/hanging isuse. (`#489 <https://github.com/ros2/ros2cli/issues/489>`_)
* Fix formatting of "ros2 topic info -v" output. (`#473 <https://github.com/ros2/ros2cli/issues/473>`_)
  * Fix formatting of "ros2 topic info -v" output
  * Improve test strictness vertical spacing of "ros2 topic info -v" output
* Added incompatible event support to ros2 topic echo and ros2 topic pub. (`#410 <https://github.com/ros2/ros2cli/issues/410>`_)
  Co-authored-by: Miaofei <miaofei@amazon.com>
* More verbose test_flake8 error messages (same as `ros2/launch_ros#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Remove ready_fn from test descriptions. (`#376 <https://github.com/ros2/ros2cli/issues/376>`_)
* Used get_available_rmw_implementations from rclpy. (`#461 <https://github.com/ros2/ros2cli/issues/461>`_)
* Add delay when retrying tests involving the CLI daemon. (`#459 <https://github.com/ros2/ros2cli/issues/459>`_)
  This is to give time for discovery to happen between the daemon node and the test fixture nodes.
* Enhanced ros2 topic info to display node name, node namespace, topic type and qos profile of the publishers and subscribers. (`#385 <https://github.com/ros2/ros2cli/issues/385>`_)
  Co-authored-by: Miaofei Mei <ameision@hotmail.com>
* Use f-string. (`#448 <https://github.com/ros2/ros2cli/issues/448>`_)
  * Use f-string
  * Remove unused variable
* Only load required entry points which improves the performance. (`#436 <https://github.com/ros2/ros2cli/issues/436>`_)
  * Extend API to exclude extensions from loading
  * Add add_subparsers_on_demand() function
  * Update all extensions to use the new API
  * Deprecate old API, add deprecation warnings
* Add support for showing info of hidden topic. (`#423 <https://github.com/ros2/ros2cli/issues/423>`_)
* [ros2topic] Use import message logic provided by rosidl_runtime_py. (`#415 <https://github.com/ros2/ros2cli/issues/415>`_)
  Connects to `#218 <https://github.com/ros2/ros2cli/issues/218>`_.
  Note that the action feedback logic in the echo verb was incorrect, resulting in a ModuleImportError.
  The new logic added in https://github.com/ros2/rosidl_runtime_py/pull/9 should fix the error.
* Use imperative mood in constructor docstring. (`#422 <https://github.com/ros2/ros2cli/issues/422>`_)
* Add timestamp to ros2topic test where needed. (`#416 <https://github.com/ros2/ros2cli/issues/416>`_)
* Contributors: Alejandro Hernández Cordero, ChenYing Kuo, Chris Lalancette, Dirk Thomas, Ivan Santiago Paunovic, Jacob Perron, Jaison Titus, Miaofei Mei, Peter Baughman, Shane Loretz, Steven! Ragnarök

0.8.6 (2019-11-19)
------------------
* [ros2topic] show default values for --qos-* Options. (`#400 <https://github.com/ros2/ros2cli/issues/400>`_)
* Fix new linter warnings as of flake8-comprehensions 3.1.0. (`#399 <https://github.com/ros2/ros2cli/issues/399>`_)
* Contributors: Dirk Thomas

0.8.5 (2019-11-14)
------------------
* 0.8.5
* Fix ros2 topic pub --node-name. (`#398 <https://github.com/ros2/ros2cli/issues/398>`_)
  * Fix ros2 topic pub --node-name
  * Give DirectNode node_name kwarg
  * Not node_name -> node_name is None
* Contributors: Shane Loretz

0.8.4 (2019-11-13)
------------------
* 0.8.4
* Merge pull request `#396 <https://github.com/ros2/ros2cli/issues/396>`_ from ros2/BMarchi/assert_from_output_tests
  [ros2topic] Assert on listener node output for ros2topic cli test
* Assert on listener node output for ros2topic cli test
* Fix ros2topic test_echo_pub.py test suite. (`#384 <https://github.com/ros2/ros2cli/issues/384>`_)
* [ros2topic] make info verb display the type of the topic. (`#379 <https://github.com/ros2/ros2cli/issues/379>`_)
* Contributors: Brian Ezequiel Marchi, Brian Marchi, Michael Carroll, Michel Hidalgo, Mikael Arguedas

0.8.3 (2019-10-23)
------------------
* 0.8.3
* Refactor test_echo_pub.py pytest into a launch test. (`#377 <https://github.com/ros2/ros2cli/issues/377>`_)
* End-to-end test coverage for CLI commands output. (`#304 <https://github.com/ros2/ros2cli/issues/304>`_)
  * Add end-to-end CLI output tests for ros2:
  - ros2action
  - ros2service
  - ros2topic
  - ros2msg
  - ros2srv
  - ros2interface
  - ros2node
  - ros2pkg
* [ros2topic] Add test timeout for tests using subprocess. (`#374 <https://github.com/ros2/ros2cli/issues/374>`_)
  In case a subprocess hangs, then we are not waiting forever.
* Move rosidl implementation details to rosidl_runtime_py. (`#371 <https://github.com/ros2/ros2cli/issues/371>`_)
  * Move rosidl implementation details to rosidl_runtime_py
  This resolves several TODOs.
  Here is the PR moving the related functions to their new home: https://github.com/ros2/rosidl_runtime_py/pull/3
  * Remove dependencies on deprecated packages
  * Remove obsolete test
  * Make linters happy :)
* Expose qos durability and reliability to ros2topic echo. (`#283 <https://github.com/ros2/ros2cli/issues/283>`_)
  * Expose durability, reliability, and preset profile QoS options to 'topic echo'.
  Also add pytests for 'topic echo' and 'topic pub' to prevent future regressions against these new features
  * Simplify echo and pub tests to not use a timer, explicitly specify timeout parameter for subprocess calls
  * Patch stdin for windows test, and increase echo timeout for arm build
  * Disable tests for now on Windows until we figure out a proper workaround
* Contributors: Emerson Knapp, Jacob Perron, Michel Hidalgo, Shane Loretz

0.8.2 (2019-10-08)
------------------
* 0.8.2
* Contributors: Dirk Thomas

0.8.1 (2019-10-04)
------------------
* 0.8.1
* Contributors: Michael Carroll

0.8.0 (2019-09-26)
------------------
* Install resource marker file for packages. (`#339 <https://github.com/ros2/ros2cli/issues/339>`_)
* Update setup.py version. (`#331 <https://github.com/ros2/ros2cli/issues/331>`_)
  Versions now match latest tag and package.xml.
* Install package manifest. (`#330 <https://github.com/ros2/ros2cli/issues/330>`_)
* Pass keyword arguments by name. (`#317 <https://github.com/ros2/ros2cli/issues/317>`_)
* Add topic pub prototype completer. (`#299 <https://github.com/ros2/ros2cli/issues/299>`_)
* Fix ros2 topic bw output units. (`#306 <https://github.com/ros2/ros2cli/issues/306>`_)
* Add no_str and no_arr options for ros2 topic echo. (`#216 <https://github.com/ros2/ros2cli/issues/216>`_)
  * Add no_str and no_arr options for ros2 topic echo
  * Modify argument help
* Print all types. (`#275 <https://github.com/ros2/ros2cli/issues/275>`_)
* Add 'topic find' verb. (`#271 <https://github.com/ros2/ros2cli/issues/271>`_)
  * Add 'topic find' verb
  * Alphabetical order
  * Use TopicTypeCompleter
  * Replace TopicTypeCompleter with message_type_completer
* Add 'topic type' verb. (`#272 <https://github.com/ros2/ros2cli/issues/272>`_)
  * Add 'topic type' verb
  * Fix doc
  * Add func return code
* Contributors: Dirk Thomas, Jacob Perron, Jeremie Deray, Michel Hidalgo, Vinnam Kim

0.7.4 (2019-05-29)
------------------
* Only allow window sizes of 1 and higher. (`#252 <https://github.com/ros2/ros2cli/issues/252>`_)
* Use system_default as qos for ros2 topic pub. (`#245 <https://github.com/ros2/ros2cli/issues/245>`_)
* Contributors: Dirk Thomas, Karsten Knese

0.7.3 (2019-05-20)
------------------
* Use rclpy qos name translations instead of defining here. (`#240 <https://github.com/ros2/ros2cli/issues/240>`_)
  * Use rclpy qos name translations instead of defining here
  * Use revised name mapping APIs
* [ros2topic] Update pub to use qos command line settings. (`#238 <https://github.com/ros2/ros2cli/issues/238>`_)
  * Update pub to use qos command line settings.
  * Clean up logic, remove type=str, add comment.
  * Address deprecation warnings.
* [ros2topic] Handle multiple namespace parts in message type. (`#237 <https://github.com/ros2/ros2cli/issues/237>`_)
  Fixes `#235 <https://github.com/ros2/ros2cli/issues/235>`_.
  Now the 'bw', 'hz', and 'delay' verbs work again.
* Fix deprecation warnings. (`#234 <https://github.com/ros2/ros2cli/issues/234>`_)
* Contributors: Emerson Knapp, Jacob Perron, Michael Carroll

0.7.2 (2019-05-08)
------------------
* Separate the yaml of messages with three dashes. (`#230 <https://github.com/ros2/ros2cli/issues/230>`_)
* Add xmllint linter test. (`#232 <https://github.com/ros2/ros2cli/issues/232>`_)
  * Add xmllint test to ament_python packages
  * Cover new packages as well
* Remove unused test dependency
* Contributors: Dirk Thomas, Jacob Perron, Mikael Arguedas

0.7.1 (2019-04-17)
------------------
* Port rostopic bw. (`#190 <https://github.com/ros2/ros2cli/issues/190>`_)
  * Copy original file for ros2topic bw porting
  This file is originally copied from: https://github.com/ros/ros_comm/blob/6e5016f4b2266d8a60c9a1e163c4928b8fc7115e/tools/rostopic/src/rostopic/__init_\_.py
  * Add rostopic bw original file link
  * Port rostopic bw to ros2topic
  enable ros2topic bw to display bandwidth used by topic.
* Contributors: Chris Ye

0.7.0 (2019-04-14)
------------------
* Use migrated message utility functions
  These functions are more generally useful outside of ros2topic and so they have been moved to rosidl_runtime_py.
* Use safe_load instead of deprecated load. (`#212 <https://github.com/ros2/ros2cli/issues/212>`_)
* Support array.array and numpy.ndarray field types. (`#211 <https://github.com/ros2/ros2cli/issues/211>`_)
* Duplicate --include-hidden-topics in list verb. (`#196 <https://github.com/ros2/ros2cli/issues/196>`_)
* Contributors: Dirk Thomas, Jacob Perron, Mikael Arguedas

0.6.3 (2019-02-08)
------------------
* Fix overindentation flake8 error. (`#192 <https://github.com/ros2/ros2cli/issues/192>`_)
* Consistent node naming. (`#158 <https://github.com/ros2/ros2cli/issues/158>`_)
  * Support for easy integration with ros2 security features by starting CLI nodes with a consistent prefix.
  * Removing unneeded comment
  * Making DirectNode visible (removing hidden node prefix) to have consistent node naming for ros2cli.
  * Start all CLI nodes as hidden.
  * Shortening the default CLI node name prefix from '_ros2cli_node' to '_ros2cli'
  * Importing HIDDEN_NODE_PREFIX from rclpy, renaming CLI_NODE_NAME_PREFIX -> NODE_NAME_PREFIX.
  * Ros2node - Importing HIDDEN_NODE_PREFIX from rclpy
  * Linter fixes.
* Contributors: AAlon, Shane Loretz

0.6.2 (2018-12-12)
------------------

0.6.1 (2018-12-06)
------------------
* 0.6.1
  bump package.xml, setup.py and setup.cfg versions
* Delay/hz/pub/echo work with action feedback topic
* Fix delay/echo/hz with hidden topics
  hz, delay, echo always check hidden topics
* Contributors: Shane Loretz

0.6.0 (2018-11-19)
------------------
* Move get_msg_class to API module
  The two methods get_msg_class and _get_msg_class are both used in delay and hz module, avoid cop-n-paste the code but move it into the api module and reuse it in both locations.
* Small changes to optimize code
  * Remove confused "string to" on help
  * Move import to the top of the file
  * Use local variable instead of multiple funcion call.
* Major function changes for hz cmd porting
  * Remove irrelevant code and reserve hz related code
  * Port rostopic hz to ros2topic based on ROS2 API format
* Add ros2topic hz original file link
* Copy original code for ros2topic hz porting
  Copy file from ROS1 and port to ros2. This file is originally from: https://github.com/ros/ros_comm/blob/6e5016f4b2266d8a60c9a1e163c4928b8fc7115e/tools/rostopic/src/rostopic/__init_\_.py
* Port rostopic delay to ros2topic
  * Remove irrelevant code and reserve hz code (ros has only one __init_\_.py file include all topic commands, ros2 has splitted commands to isolated file)
  * Major functional changes of delay cmd with ROS2 API
  * Update license format to pass test_copyright
  * Use Time duration to compute the delay
  * Check window_size as non-negative integer, fix no print when set window as 1
* Add rostopic delay original file link
* Copy original file for ros2topic delay porting
  This file is originally copied from: https://github.com/ros/ros_comm/blob/6e5016f4b2266d8a60c9a1e163c4928b8fc7115e/tools/rostopic/src/rostopic/__init_\_.py
* [ros2topic] use a timer instead of time.sleep. (`#141 <https://github.com/ros2/ros2cli/issues/141>`_)
  time.sleep will add the time the publish call takes to each cycle. Use a timer to avoid pub rate loss.
* Contributors: Chris Ye

0.5.4 (2018-08-20)
------------------
* Don't truncate dictionary keys. (`#137 <https://github.com/ros2/ros2cli/issues/137>`_)
* Fix echo sometimes printing ..... (`#135 <https://github.com/ros2/ros2cli/issues/135>`_)
* [ros2topic] add missing rclpy dependency. (`#134 <https://github.com/ros2/ros2cli/issues/134>`_)
* Fix echo for big array messages. (`#126 <https://github.com/ros2/ros2cli/issues/126>`_)
  Issue1: ros2 topic echo pointcould2(big arrays), has no response, updated the logical to make more sensible.
  a. (by default) full_length=false, truncate_length=128, then print max 128 (fix big arrays issue)
  b. pass truncate_length=X, then print max X.
  c. pass full_length=true (whatever truncate_length), then set truncate_length=None and print full_length.
  Issue2: missed truncate_length to _convert_value().
  Since truncate_length is a key argument, pass it explicitly to _convert_value()
* Contributors: Chris Ye, Mikael Arguedas, Shane Loretz

0.5.3 (2018-07-17)
------------------
* Merge pull request `#123 <https://github.com/ros2/ros2cli/issues/123>`_ from ros2/limit_printing
  [topic pub] add option to limit printing published msgs
* Remove default node name
* [topic pub] add option to limit printing published msgs
* Contributors: Dirk Thomas

0.5.2 (2018-06-28)
------------------
* Fix echo for nested messages. (`#119 <https://github.com/ros2/ros2cli/issues/119>`_)
  * Fix echo for nested messages
  * Use string representation for bytes
* Contributors: Dirk Thomas

0.5.1 (2018-06-27 12:27)
------------------------

0.5.0 (2018-06-27 12:17)
------------------------
* Pass actual node object to subscriber function. (`#116 <https://github.com/ros2/ros2cli/issues/116>`_)
* Add pytest markers to linter tests
* Ignore F841 from latest Pyflakes release. (`#93 <https://github.com/ros2/ros2cli/issues/93>`_)
* Info verb for ros2topic. (`#88 <https://github.com/ros2/ros2cli/issues/88>`_)
  * Info verb for ros2 topic
  * Fix flake8 issues with the existing code in info.py
  * Add unit test for test_info()
  * Count publishers and subscribers in topic into
  * Add test for `topic info`
  * Fix flake8 issues.
  * Address PR feedback:
  - Update the output text
  - Rename the test topic name
  - Delete obsolete code
  * Use contextlib.redirect_stdout instead of a custom decorator
  * Remove single use vars
* Set zip_safe to avoid warning during installation. (`#83 <https://github.com/ros2/ros2cli/issues/83>`_)
* Allow to pass a node name to ros2 topic pub. (`#82 <https://github.com/ros2/ros2cli/issues/82>`_)
* Print full help when no command is passed. (`#81 <https://github.com/ros2/ros2cli/issues/81>`_)
* Contributors: Dirk Thomas, Mikael Arguedas, Nick Medveditskov

0.4.0 (2017-12-08)
------------------
* [ros2topic] pub: add --repeat. (`#66 <https://github.com/ros2/ros2cli/issues/66>`_)
  * First shot at passing -r argument
  * [ros2topic] add once and rate parameters
  * [ros2service] add once and rate parameters
  * Simplify logic, add sleepd for once publisher and remove argparse
  * Fix spelling
  * Format default the same as argparse does
  * Format default the same as argparse does
  * Move logic to the right function
  * Mimic ros2topic and remove extra logic
  * Consistent with services
* Merge pull request `#64 <https://github.com/ros2/ros2cli/issues/64>`_ from ros2/add_type_completer
  add type completer for 'topic pub' and 'service call'
* Add type completer for 'topic pub' and 'service call'
* Remove test_suite, add pytest as test_requires
* Make sure to check errors when expanding the topic name. (`#58 <https://github.com/ros2/ros2cli/issues/58>`_)
  * Make sure to check errors when expanding the topic name.
  We need to catch ValueErrors when actually doing the expansion,
  then InvalidTopicNameException when doing the validation.
  * Switch to using the string from the original exception.
* Support non-absolute topic names. (`#57 <https://github.com/ros2/ros2cli/issues/57>`_)
  * Support non-absolute topic names.
  If the user passes "/topic_name" to the ros2 echo
  command, it works properly.  If they pass "topic_name"
  to the ros2 echo command, it fails to match.  This
  change just allows us to deal with non-absolute topic
  names.
* 0.0.3
* Fix request message population. (`#56 <https://github.com/ros2/ros2cli/issues/56>`_)
  * Use set_msg_fields
  * Remove unused comment
  * Move function and error definition to api module
  * Use message filling method from ros2topic
  * Alphabetical order
* Merge pull request `#48 <https://github.com/ros2/ros2cli/issues/48>`_ from ros2/improve_error_message
  better error message when passing an invalid value to ros2 topic pub
* Better error message when passing an invalid value to ros2 topic pub
* Use test_msgs. (`#47 <https://github.com/ros2/ros2cli/issues/47>`_)
  * Use test_msgs instead of test_communication
  * Remove unused message
  * Test all messages with fixtures
* Merge pull request `#46 <https://github.com/ros2/ros2cli/issues/46>`_ from ros2/flake8_plugins
  update style to satisfy new flake8 plugins
* Update style to satisfy new flake8 plugins
* Implicitly inherit from object. (`#45 <https://github.com/ros2/ros2cli/issues/45>`_)
* 0.0.2
* Merge pull request `#36 <https://github.com/ros2/ros2cli/issues/36>`_ from ros2/improve_error_message
  better error message
* Better error message
* Update test
* Truncate arrays, bytes, and strings by default, add option to show in full or use custom threshold. (`#31 <https://github.com/ros2/ros2cli/issues/31>`_)
  * Truncate arrays, bytes, and strings by default, add option to show in full or use custom threshold
  * Add short options
* Merge pull request `#27 <https://github.com/ros2/ros2cli/issues/27>`_ from ros2/also_catch_value_errors
  also handle ValueError nicely
* Also handle ValueError nicely
* Merge pull request `#24 <https://github.com/ros2/ros2cli/issues/24>`_ from ros2/recursive_msg_population
  fix population of recursive message fields
* Fix population of recursive message fields
* Use yaml for parsing msg and srv values. (`#19 <https://github.com/ros2/ros2cli/issues/19>`_)
* Merge pull request `#15 <https://github.com/ros2/ros2cli/issues/15>`_ from ros2/various_fixes
  various fixes and improvements
* Add missing dependency on yaml
* Various fixes and improvements
* Revert no_demangle option until it can be fixed. (`#9 <https://github.com/ros2/ros2cli/issues/9>`_)
* Refactor get topic names and types. (`#4 <https://github.com/ros2/ros2cli/issues/4>`_)
  * Ros2topic: use rclpy utility
  * Ros2topic: fixup
  * Ros2topic: support multiple types
  * Ros2service: initial commit
  * Ros2topic: support no_demangle
  * Fix include order
  * Missed a commit
  * Ros2service: add pep257 tests
  * Fix echo to support multiple types
  * Improve shutdown behavior of call, add loop option
  * Address comments
* Merge pull request `#5 <https://github.com/ros2/ros2cli/issues/5>`_ from ros2/pep257
  add pep257 tests
* Add pep257 tests
* Merge pull request `#1 <https://github.com/ros2/ros2cli/issues/1>`_ from ros2/initial_features
  Entry point, plugin system, daemon, existing tools
* Add ros2topic echo, list, pub including previous tests for yaml/csv output
* Contributors: Chris Lalancette, Dirk Thomas, Mikael Arguedas, William Woodall
