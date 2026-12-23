^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2doctor
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.44.0 (2026-12-23)
-------------------
* Move Audrow Nash from maintainer to author (`#1471 <https://github.com/ros2/ros2cli/issues/1471>`_)
* ros2doctor: fix the action counts and ignore hidden topics (`#1447 <https://github.com/ros2/ros2cli/issues/1447>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* ros2doctor: stop hello with Ctrl-C and fix its argument errors (`#1448 <https://github.com/ros2/ros2cli/issues/1448>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add rosdoc2 documentation for ros2doctor (`#1445 <https://github.com/ros2/ros2cli/issues/1445>`_)
  Claude-Session: https://claude.ai/code/session_01TwQfZpRn7cjY66P7jMGHwb
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Alejandro Hernández Cordero, Audrow Nash

0.43.0 (2026-12-09)
-------------------
* Use the daemon for endpoint counts in ros2doctor reports (`#1395 <https://github.com/ros2/ros2cli/issues/1395>`_)
  The topic and service reports get their names through `NodeStrategy`,
  which asks the daemon, but then count the endpoints with a new
  `DirectNode`. That node only spins for 0.5 seconds before it is used,
  so on a loaded machine it may not have finished discovery, and the
  report lists the right names with counts of 0. The action report has
  the same problem and can report no actions at all.
  This makes `test_report` flaky. It failed with rmw_fastrtps_cpp in
  https://ci.ros2.org/job/nightly_linux-aarch64_debug/3780/, with a
  different section of the report empty on each invocation.
  Use `NodeStrategy` for the counts too, in the topic check and in the
  topic, service and action reports, so they come from the same graph
  as the names. Without a running daemon, `NodeStrategy` still falls
  back to a direct node.
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Use RMW isolation in ros2doctor test_api (`#1389 <https://github.com/ros2/ros2cli/issues/1389>`_)
* Remove deprecated FASTRTPS_DEFAULT_PROFILES_FILE from ros2doctor (`#1381 <https://github.com/ros2/ros2cli/issues/1381>`_)
  `rmw_fastrtps` only reads it through a fallback deprecated in
  https://github.com/ros2/rmw_fastrtps/pull/806 (Kilted), which is being
  removed.
* Add FASTDDS_DEFAULT_PROFILES_FILE to ros2doctor's environment variables (`#1380 <https://github.com/ros2/ros2cli/issues/1380>`_)
  Fast DDS 3 renamed `FASTRTPS_DEFAULT_PROFILES_FILE` to
  `FASTDDS_DEFAULT_PROFILES_FILE`, but only the old name was listed.
  This should be backported to Lyrical, which also uses Fast DDS 3.
* Update ros2doctor's rmw_connextdds environment variables for Rolling (`#1375 <https://github.com/ros2/ros2cli/issues/1375>`_)
  `rmw_connextdds` no longer supports
  `RMW_CONNEXT_USE_DEFAULT_PUBLISH_MODE`, which has been ignored since it
  was deprecated in Lyrical, so there is no point in reporting it.
  * Add `RMW_CONNEXT_DISCOVERY_TOPICS_PUBLISH_MODE`, from
  https://github.com/ros2/rmw_connextdds/pull/240.
  * Remove `RMW_CONNEXT_LEGACY_RMW_COMPATIBILITY_MODE`, which
  `rmw_connextdds` stopped reading in
  https://github.com/ros2/rmw_connextdds/pull/257.
* Fix wrong and missing rmw_connextdds environment variables in ros2doctor (`#1377 <https://github.com/ros2/ros2cli/issues/1377>`_)
  Some entries were derived from the names of `rmw_connextdds` macros
  instead of the environment variables they define:
  * Remove `RMW_CONNEXT_ENV_UDP_INTERFACE`: only `rmw_connextddsmicro`
  reads `RMW_CONNEXT_UDP_INTERFACE`.
  * Rename `RMW_CONNEXT_OLD_RMW_COMPATIBILITY_MODE` to
  `RMW_CONNEXT_LEGACY_RMW_COMPATIBILITY_MODE`.
  * Replace `RMW_CONNEXT_SECURITY_LOG\_*` with `ROS_SECURITY_LOG\_*`, and
  move them to the ROS environment variables, since `rmw_fastrtps_cpp`
  also reads them.
  Also add `RMW_CONNEXT_USER_TOPICS_PUBLISH_MODE`, from
  https://github.com/ros2/rmw_connextdds/pull/224.
* Add trailing commas to ros2doctor's environment variable lists (`#1372 <https://github.com/ros2/ros2cli/issues/1372>`_)
  Add a trailing comma after the last item of each list constant, so
  that adding an item at the end does not require modifying the
  previous line, which also makes it harder to miss a comma and
  silently concatenate two items.
* Fix missing comma in ros2doctor's list of ROS environment variables (`#1371 <https://github.com/ros2/ros2cli/issues/1371>`_)
  `'ROS_TRACE_DIR'` was missing a trailing comma, so it was concatenated
  with the next item into `'ROS_TRACE_DIRRMW_IMPLEMENTATION'`. As a
  result, the environment report never included `ROS_TRACE_DIR` or
  `RMW_IMPLEMENTATION`, even when they were set. This was introduced in
  https://github.com/ros2/ros2cli/pull/1045. Also update the environment
  report test, which expected `RMW_IMPLEMENTATION` to be missing from
  the report even though it sets it.
  Lyrical also has this issue.
* Stop reporting RCUTILS_CONSOLE_STDOUT_LINE_BUFFERED in ros2doctor (`#1370 <https://github.com/ros2/ros2cli/issues/1370>`_)
  `RCUTILS_CONSOLE_STDOUT_LINE_BUFFERED` has been ignored by `rcutils`
  since https://github.com/ros2/rcutils/pull/196 (Foxy), so there is no
  point in reporting it.
* Contributors: Abderahmane BENALI, Chris Lalancette, Christophe Bedard

0.42.2 (2026-11-03)
-------------------

0.42.1 (2026-10-23)
-------------------
* Remove rmw_fastrtps_dynamic_cpp (`#1331 <https://github.com/ros2/ros2cli//issues/1331>`_)
* Remove unused main args from test fixtures (`#1299 <https://github.com/ros2/ros2cli//issues/1299>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#1297 <https://github.com/ros2/ros2cli//issues/1297>`_)
* Contributors: Christophe Bedard, Danil Belov, Michael Carroll

0.42.0 (2026-09-01)
-------------------
* Add multicast options to ros2 doctor hello (`#1267 <https://github.com/ros2/ros2cli/issues/1267>`_)
* Contributors: Miko Parkkinen

0.41.1 (2026-07-15)
-------------------

0.41.0 (2026-05-06)
-------------------

0.40.7 (2026-04-30)
-------------------

0.40.5 (2026-03-07)
-------------------
* Fix future flake8 regressions (`#1196 <https://github.com/ros2/ros2cli//issues/1196>`_)
* Contributors: Michael Carlstrom

0.40.4 (2026-01-07)
-------------------

0.40.3 (2025-12-09)
-------------------
* Remove importlib packages (`#1117 <https://github.com/ros2/ros2cli/issues/1117>`_)
* Harden ros2doctor system calls. (`#1118 <https://github.com/ros2/ros2cli/issues/1118>`_)
* Contributors: Michael Carlstrom, Tomoya Fujita

0.40.2 (2025-11-18)
-------------------
* Add error handling when parsing package locally (`#1108 <https://github.com/ros2/ros2cli//issues/1108>`_)
* Contributors: mini-1235

0.40.1 (2025-09-11)
-------------------
* Fujitatomoya/clearup isolated ros2daemon (`#1098 <https://github.com/ros2/ros2cli/issues/1098>`_)
* [ros2doctor] Environment Report (`#1045 <https://github.com/ros2/ros2cli/issues/1045>`_)
* Restore environment variables after launch tests (`#1086 <https://github.com/ros2/ros2cli/issues/1086>`_)
* Contributors: Michael Carlstrom, Scott K Logan, Tomoya Fujita

0.40.0 (2025-07-29)
-------------------
* add warning notice for ros2 doctor --report. (`#1079 <https://github.com/ros2/ros2cli/issues/1079>`_)
* [ros2doctor] Add Action Report (`#1076 <https://github.com/ros2/ros2cli/issues/1076>`_)
* Use rmw_test_fixture to isolate ros2cli tests (`#1062 <https://github.com/ros2/ros2cli/issues/1062>`_)
* fix setuptools deprecations (`#1066 <https://github.com/ros2/ros2cli/issues/1066>`_)
* Add Service report similar to topic report (`#1059 <https://github.com/ros2/ros2cli/issues/1059>`_)
* Contributors: Michael Carlstrom, Scott K Logan, Tomoya Fujita, mosfet80

0.39.2 (2025-07-01)
-------------------
* Make sure to install py.typed files (`#1058 <https://github.com/ros2/ros2cli/issues/1058>`_)
* Contributors: Christophe Bedard

0.39.1 (2025-06-19)
-------------------
* Export Typing information (`#1041 <https://github.com/ros2/ros2cli/issues/1041>`_)
* Fix stringifying InterfaceFlags when the flags are empty. (`#1026 <https://github.com/ros2/ros2cli/issues/1026>`_)
* Contributors: Chris Lalancette, Michael Carlstrom

0.39.0 (2025-04-25)
-------------------

0.38.0 (2025-04-25)
-------------------
* Allow zenoh tests to run with multicast (`#992 <https://github.com/ros2/ros2cli/issues/992>`_)
* Skip QoS compatibility test on Zenoh (`#985 <https://github.com/ros2/ros2cli/issues/985>`_)
* Contributors: Alejandro Hernández Cordero, Michael Carroll

0.37.0 (2025-02-02)
-------------------

0.36.1 (2024-12-20)
-------------------

0.36.0 (2024-11-20)
-------------------
* New flag and code update for its use (`#942 <https://github.com/ros2/ros2cli/issues/942>`_)
* Contributors: Angel LoGa

0.35.0 (2024-10-03)
-------------------

0.34.1 (2024-07-29)
-------------------
* Switch to using rclpy.init context manager. (`#918 <https://github.com/ros2/ros2cli/issues/918>`_)
* Contributors: Chris Lalancette

0.34.0 (2024-06-17)
-------------------
* Revamp how we get network information in ros2doctor. (`#910 <https://github.com/ros2/ros2cli/issues/910>`_)
* Contributors: Chris Lalancette

0.33.0 (2024-04-26)
-------------------

0.32.0 (2024-04-16)
-------------------
* Remove references to https://index.ros.org (`#897 <https://github.com/ros2/ros2cli/issues/897>`_)
* Contributors: Chris Lalancette

0.31.2 (2024-03-27)
-------------------

0.31.1 (2024-02-07)
-------------------

0.31.0 (2024-01-24)
-------------------

0.30.1 (2023-12-26)
-------------------

0.30.0 (2023-11-06)
-------------------
* (ros2doctor) fix PackageCheck (`#860 <https://github.com/ros2/ros2cli/issues/860>`_)
  * (ros2doctor)(package) improve result string generation
* Contributors: Matthijs van der Burgh

0.29.1 (2023-10-04)
-------------------

0.29.0 (2023-08-21)
-------------------

0.28.0 (2023-07-11)
-------------------

0.27.0 (2023-06-07)
-------------------

0.26.1 (2023-05-11)
-------------------
* Shutdown ros2doctor hello when ctrl-c is received (`#826 <https://github.com/ros2/ros2cli/issues/826>`_)
* Contributors: Michael Carroll

0.26.0 (2023-04-28)
-------------------

0.25.0 (2023-04-18)
-------------------
* Make all of the dependencies in pure Python packages exec_depend. (`#823 <https://github.com/ros2/ros2cli/issues/823>`_)
* Contributors: Chris Lalancette

0.24.1 (2023-04-12)
-------------------

0.24.0 (2023-04-11)
-------------------
* Enable document generation using rosdoc2 (`#811 <https://github.com/ros2/ros2cli/issues/811>`_)
  * Fix warnings for ros2component, ros2doctor, ros2interface, and ros2node
* Contributors: Yadu

0.23.0 (2023-03-02)
-------------------

0.22.0 (2023-02-14)
-------------------
* [rolling] Update maintainers - 2022-11-07 (`#776 <https://github.com/ros2/ros2cli/issues/776>`_)
* Contributors: Audrow Nash

0.21.0 (2022-11-02)
-------------------

0.20.0 (2022-09-13)
-------------------

0.19.0 (2022-04-29)
-------------------

0.18.3 (2022-04-08)
-------------------
* Fix importlib_metadata warning on Python 3.10. (`#706 <https://github.com/ros2/ros2cli/issues/706>`_)
* Contributors: Chris Lalancette

0.18.2 (2022-03-30)
-------------------
* Add timeout to kill hanging tests (`#701 <https://github.com/ros2/ros2cli/issues/701>`_)
* Contributors: Audrow Nash

0.18.1 (2022-03-28)
-------------------

0.18.0 (2022-03-01)
-------------------

0.17.1 (2022-01-25)
-------------------

0.17.0 (2022-01-25)
-------------------
* Switch ros2 doctor to using psutil for network checks. (`#687 <https://github.com/ros2/ros2cli/issues/687>`_)
* Contributors: Chris Lalancette

0.16.1 (2022-01-14)
-------------------

0.16.0 (2022-01-14)
-------------------
* Depend on launch packages instead of ros_testing to avoid circular dependency (`#685 <https://github.com/ros2/ros2cli/issues/685>`_)
* Contributors: Shane Loretz

0.15.0 (2021-11-18)
-------------------
* Update maintainers to Aditya Pande, Audrow Nash, and Michael Jeronimo (`#673 <https://github.com/ros2/ros2cli/issues/673>`_)
* Updated maintainers (`#670 <https://github.com/ros2/ros2cli/issues/670>`_)
* Add changelogs (`#635 <https://github.com/ros2/ros2cli/issues/635>`_)
* Improve ros2 doctor on Windows. (`#631 <https://github.com/ros2/ros2cli/issues/631>`_)
* Contributors: Aditya Pande, Audrow Nash, Ivan Santiago Paunovic

0.14.0 (2021-04-26)
-------------------
* Add QoS compatibility check and report. (`#621 <https://github.com/ros2/ros2cli/issues/621>`_)
* Continue to next iteration after exceptions in generate_reports. (`#623 <https://github.com/ros2/ros2cli/issues/623>`_)
* Contributors: Alberto Soragna, Audrow Nash

0.13.0 (2021-04-06)
-------------------

0.12.0 (2021-03-02)
-------------------
* Remove maintainer. (`#597 <https://github.com/ros2/ros2cli/issues/597>`_)
* Add Audrow as a maintainer. (`#591 <https://github.com/ros2/ros2cli/issues/591>`_)
* Contributors: Audrow Nash, Claire Wang

0.11.0 (2021-01-25)
-------------------
* Support Python 3.8-provided importlib.metadata. (`#585 <https://github.com/ros2/ros2cli/issues/585>`_)
* Contributors: Scott K Logan

0.10.1 (2020-12-08)
-------------------

0.10.0 (2020-11-02)
-------------------
* Update maintainers. (`#568 <https://github.com/ros2/ros2cli/issues/568>`_)
* Remove pkg_resources from ros2doctor. (`#537 <https://github.com/ros2/ros2cli/pull/537>`_)
* Make ros2doctor depend on ros_environment and fix platform.py bug on error. (`#538 <https://github.com/ros2/ros2cli/issues/538>`_)
* Refactor ros2doctor hello verb. (`#521 <https://github.com/ros2/ros2cli/issues/521>`_)
* Contributors: Chris Lalancette, Claire Wang, Michel Hidalgo

0.9.5 (2020-06-01)
------------------

0.9.4 (2020-05-26)
------------------
* Ensure ros2doctor ROS nodes have valid names. (`#513 <https://github.com/ros2/ros2cli/issues/513>`_)
* Contributors: Michel Hidalgo

0.9.3 (2020-05-13)
------------------

0.9.2 (2020-05-08)
------------------

0.9.1 (2020-05-06)
------------------

0.9.0 (2020-04-29)
------------------
* Make sure to add ros2doctor verbs to the extension points. (`#495 <https://github.com/ros2/ros2cli/issues/495>`_)
* [ros2doctor] Only report topic warnings if publisher or subscription count is zero. (`#472 <https://github.com/ros2/ros2cli/issues/472>`_)
  Before the tool was generating many false positives as it is a valid configuration
  to have an unequal number of publishers and subscriptions on a given topic.
  This change makes it so we only provide a warning if one of the counts is zero and the
  other is not. Although this is still a legitimate configuration, it seems more likely to be
  a problem and worth reporting.
* More verbose test_flake8 error messages (same as `ros2/launch_ros#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Prefix ros2doctor node names with 'ros2doctor\_'. (`#451 <https://github.com/ros2/ros2cli/issues/451>`_)
  This fixes an error when the hostname starts
  with an illegal character for a node name
  (e.g. a number).
* [ros2doctor] Handle non-metapackages in rosdistro check. (`#452 <https://github.com/ros2/ros2cli/issues/452>`_)
  Otherwise, we get a KeyError and get warnings about not being able to find versions for certain packages.
* [ros2doctor] Improve doctor_warn() . (`#445 <https://github.com/ros2/ros2cli/issues/445>`_)
  * Decouple warning/error msg from result to show traceback
  * Update print statement to use f-string
  * Remove None return and add error catching
  * Specify stacklevel; add doctor_error
* Multimachine communication. (`#432 <https://github.com/ros2/ros2cli/issues/432>`_)
  * Add verb call
  * Add verb entry point
  * Put executor.spin in its own thread
  * Update args
  * Add missing whitespace
  * Add summary table doc string
  * Fix exception ignore traceback
  * Fix mixed up sub/receive dicts
  * Reapply changes
  * Add option and verbose name, enforce node name uniqueness, add context lock. prefix variables, add infinite loop
  * Change verb naem
  * Add single host test case
  * Add rclpy dependency
  * Correct typo, remove stderr from test
  * Restart daemon to resolve CI runtime error
  * Replace ready_fn with ReadyToTest()
* [ros2doctor] Check for deprecated packages. (`#388 <https://github.com/ros2/ros2cli/issues/388>`_)
  * Check local package versions against rosdistro
* Revert "simplify helper function"
  This reverts commit 2c1768d1f464aa6e8d7f4cb162a5e36647036a43.
* Simplify helper function
* Update network check to fix missing flags on Windows . (`#404 <https://github.com/ros2/ros2cli/issues/404>`_)
  * Add no flags scenario
* Contributors: Chris Lalancette, Claire Wang, Dirk Thomas, Jacob Perron, claireyywang

0.8.6 (2019-11-19)
------------------

0.8.5 (2019-11-14)
------------------
* 0.8.5
* Contributors: Shane Loretz

0.8.4 (2019-11-13)
------------------
* 0.8.4
* Update headline to capital letters. (`#383 <https://github.com/ros2/ros2cli/issues/383>`_)
* Contributors: Claire Wang, Michael Carroll

0.8.3 (2019-10-23)
------------------
* 0.8.3
* Update failed modules message. (`#380 <https://github.com/ros2/ros2cli/issues/380>`_)
  * Update failed modules message
  The message previously said, for example
  ```
  Failed modules are  network
  ```
  Which is confusing when there's only one module
  Changing to:
  ```
  Failed modules: network
  ```
  Which works if there's one or more failed modules
  * Remove double space
* Fix AttributeError. (`#370 <https://github.com/ros2/ros2cli/issues/370>`_)
* Add new args. (`#354 <https://github.com/ros2/ros2cli/issues/354>`_)
* Contributors: Claire Wang, Marya Belanger, Shane Loretz

0.8.2 (2019-10-08)
------------------
* 0.8.2
* Contributors: Dirk Thomas

0.8.1 (2019-10-04)
------------------
* 0.8.1
* Ros2doctor: add topic check. (`#341 <https://github.com/ros2/ros2cli/issues/341>`_)
  * Add topic check&report
  * Add topic check&report
  * Add topic test, tbc
  * Add topic report unit test
  * Correct docstring
* Contributors: Claire Wang, Michael Carroll

0.8.0 (2019-09-26)
------------------
* Install resource marker file for packages. (`#339 <https://github.com/ros2/ros2cli/issues/339>`_)
* Ros2doctor: add `--include-warning` arg. (`#338 <https://github.com/ros2/ros2cli/issues/338>`_)
  * Add include-warning arg
  * Rm whitespace
  * Update arg usage
  * Simplify error/warning mechanism
  * Simplify run_checks param
* Add warning and error handling for `ifcfg` import on Windows and OSX. (`#332 <https://github.com/ros2/ros2cli/issues/332>`_)
  * Add error handling for ifcfg and check/report type
  * Modify check/report warning msgs
  * Fix code format
  * Fix grammar
  * Fix var refed before declared exception
  * Remove type check
  * Update network check/report rtypes
  * Move report if/else block
  * Remove report inits
* Add RMW name to report . (`#335 <https://github.com/ros2/ros2cli/issues/335>`_)
  * Add rmw library info
  * Add middleware name
  * Add entry point
* Make network check case-insensitive. (`#334 <https://github.com/ros2/ros2cli/issues/334>`_)
  * Make network check case-insensitive
  * Update case insensitive function call
* Install package manifest. (`#330 <https://github.com/ros2/ros2cli/issues/330>`_)
* Update README entry point examples. (`#329 <https://github.com/ros2/ros2cli/issues/329>`_)
* Update report feature with new argument, add temp fix for ifcfg module . (`#324 <https://github.com/ros2/ros2cli/issues/324>`_)
  * Add network checks and report
  * Network shenanigens
  * Network shenanigens
  * Network shenanigens
  * Add network check and report
  * Update code format
  * Revised code format
  * Added rosdep key ifcfg-pip
  * Revise code
  * Working on report format
  * Improving report
  * Update platform report format
  * Update network report format
  * Add format print
  * Add --report_failed feature
  * Improving report format
  * Temp fix ifcfg import module
  * Update build dep
  * Fix flake8
  * Fix flake8
  * Add abc and Report class
  * Implement ABC for each check and report and udpate format print
  * Update ifcfg import error, fix code format
  * Add newlines
  * Update warning msgs
  * Fix code format
  * Update report of failed checks
  * Update run_check
  * Udpate generate_report
  * Add sphinx style docstring and type annotations
  * Add context manager for custom warning msg
  * Fixed flakey issues
  * Update Check and Report class error handling
  * Fix report refed before assigned mistake
  * Add failed entry point name
  * Remove pass from try/except
  * Add error handling for check/report
  * Change ValueError to Exception
* Removing ifcfg_vendor. (`#323 <https://github.com/ros2/ros2cli/issues/323>`_)
* Add network configuration check and report to ros2doctor. (`#319 <https://github.com/ros2/ros2cli/issues/319>`_)
  * Add network checks and report
  * Network shenanigens
  * Network shenanigens
  * Network shenanigens
  * Add network check and report
  * Update code format
  * Revised code format
  * Add ifcfg-pip rosdep key
  waiting for rosdistro PR approval https://github.com/ros/rosdistro/pull/22071
  * Added rosdep key ifcfg-pip
  * Revise code
* Add ros2doctor README. (`#318 <https://github.com/ros2/ros2cli/issues/318>`_)
  * Add README
  * Update sentence to new line
  * Update grammer
  Co-Authored-By: Marya Belanger <marya@openrobotics.org>
  * Update grammer
  Co-Authored-By: Marya Belanger <marya@openrobotics.org>
  * Update grammer
  Co-Authored-By: Marya Belanger <marya@openrobotics.org>
  * Update grammar
  Co-Authored-By: Marya Belanger <marya@openrobotics.org>
* Add distribution check and report feature to `ros2 doctor` command  . (`#311 <https://github.com/ros2/ros2cli/issues/311>`_)
  * Created ros2debug package
  * Created setup verb, need revision
  * Added simple setup check
  * Added simple setup check, need testing
  * Added four standard tests
  * Add new line to end of file
  * Corrected code format
  * Update debug api Signed-off by: Claire Wang clairewang@openrobotics.org
  * Update code format
  * Added rosdistro
  * Fixed style and added rosdistro
  * Fixed code style
  * Corrected code style
  * Added network interface print command
  * Leave out network verb, change cmd name to doctor, add alias wtf
  * Remove network.py
  * Add version, rosdistro, platformdist, fallback checks, fallback checks
  * Add wtf alias, separate checks and report
  * Remove duplicates, correct grammer
  * Add entrypoints for checks and report, output failed checks
  * Corrected code format
  * Reformat report, correct typo
* Contributors: Claire Wang, Dirk Thomas

0.7.4 (2019-05-29)
------------------

0.7.3 (2019-05-20)
------------------

0.7.2 (2019-05-08)
------------------

0.7.1 (2019-04-17)
------------------

0.7.0 (2019-04-14)
------------------

0.6.3 (2019-02-08)
------------------

0.6.2 (2018-12-12)
------------------

0.6.1 (2018-12-06)
------------------

0.6.0 (2018-11-19)
------------------

0.5.4 (2018-08-20)
------------------

0.5.3 (2018-07-17)
------------------

0.5.2 (2018-06-28)
------------------

0.5.1 (2018-06-27 12:27)
------------------------

0.5.0 (2018-06-27 12:17)
------------------------

0.4.0 (2017-12-08)
------------------
