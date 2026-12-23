^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2cli
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.44.0 (2026-12-23)
-------------------
* Move Audrow Nash from maintainer to author (`#1471 <https://github.com/ros2/ros2cli/issues/1471>`_)
* Do not use the daemon when ROS 2 security is enabled (`#1468 <https://github.com/ros2/ros2cli/issues/1468>`_)
  When a ros2 command runs with ROS_SECURITY_ENABLE=true, NodeStrategy
  spawns the daemon silently. The daemon inherits the security enclave
  of that shell, outlives it, and answers graph queries over
  unauthenticated localhost XML-RPC, so a local process without any
  security credentials can read the secured graph through it. A daemon
  that is already running may also hold another enclave or none, so its
  answers do not match what the caller's enclave can discover.
  NodeStrategy now neither spawns nor uses the daemon when security is
  enabled, and uses a direct node with the caller's own enclave instead,
  as --no-daemon does. An explicit `ros2 daemon start` still works but
  warns that the daemon answers graph queries from any local process.
  Fixes `ros2/sros2#315 <https://github.com/ros2/sros2/issues/315>`_
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Keep the ros2 daemon log messages out of /rosout (`#1452 <https://github.com/ros2/ros2cli/issues/1452>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Fix before_invocation parameter count for bound method hooks (`#1463 <https://github.com/ros2/ros2cli/issues/1463>`_)
  inspect.signature() already excludes the bound first argument (self or cls)
  for bound methods in Python 3, so subtracting 1 when inspect.ismethod(hook)
  is True misclassified single-parameter bound method hooks as taking zero
  arguments.
  Fixes `#1461 <https://github.com/ros2/ros2cli/issues/1461>`_
  Co-authored-by: linxianchen <270315728+linxianchen@users.noreply.github.com>
* Fix --verbose in ros2 extension_points and extensions (`#1405 <https://github.com/ros2/ros2cli/issues/1405>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Fix empty and invalid ROS_DOMAIN_ID in the daemon (`#1403 <https://github.com/ros2/ros2cli/issues/1403>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add rosdoc2 documentation for ros2cli (`#1402 <https://github.com/ros2/ros2cli/issues/1402>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Alejandro Hernández Cordero, Audrow Nash, Tomoya Fujita, linxianchen

0.43.0 (2026-12-09)
-------------------
* Don't parse pytest's arguments in test_default_arguments (`#1399 <https://github.com/ros2/ros2cli/issues/1399>`_)
  parse_args() with no arguments parses sys.argv, which is pytest's
  command line, so the test failed whenever pytest was given any
  arguments.  Pass an empty list as the other tests in the file do.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Look up the ros2cli entry points only once per command level (`#1364 <https://github.com/ros2/ros2cli/issues/1364>`_)
  add_subparsers_on_demand() called get_entry_points() to find the names
  of the commands or verbs, and then load_entry_points() called it again
  to load the selected one.  Each call scans the metadata of every
  installed distribution, which takes about 20 ms in a full workspace.
  This doesn't seem like much, but it happens for every ros2
  command invocation, so it adds up.
  Pass the entry points that were already looked up through
  get_command_extensions() and instantiate_extensions() to
  load_entry_points(), so each level of the command line is only scanned
  once.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Chris Lalancette

0.42.2 (2026-11-03)
-------------------
* Add color output utilities and tests (`#1248 <https://github.com/ros2/ros2cli//issues/1248>`_)
* Contributors: Peng Wang

0.42.1 (2026-10-23)
-------------------
* Accept loopback clients in LocalXMLRPCServer (`#1241 <https://github.com/ros2/ros2cli//issues/1241>`_)
* Added valid integer value checking to avoid an uncaught ValueError (`#1296 <https://github.com/ros2/ros2cli//issues/1296>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#1297 <https://github.com/ros2/ros2cli//issues/1297>`_)
* Contributors: JasperGrant, Michael Carroll

0.42.0 (2026-09-01)
-------------------
* Keep leading '~' unquoted in zsh completion. (`#1279 <https://github.com/ros2/ros2cli/issues/1279>`_) (`#1281 <https://github.com/ros2/ros2cli/issues/1281>`_)
* support ""ros2 action info (-v)" with ActionEndpointInfo. (`#1262 <https://github.com/ros2/ros2cli/issues/1262>`_)
* Contributors: Tomoya Fujita

0.41.1 (2026-07-15)
-------------------
* Allow configuring the daemon inactivity timeout (`#1240 <https://github.com/ros2/ros2cli//issues/1240>`_)
* ros2daemon also uses node logger to store log in the file system. (`#1237 <https://github.com/ros2/ros2cli//issues/1237>`_)
* Check socket is actually freed and reusable during shutdown daemon. (`#1230 <https://github.com/ros2/ros2cli//issues/1230>`_)
* Contributors: Abderahmane BENALI, Tomoya Fujita

0.41.0 (2026-05-06)
-------------------

0.40.7 (2026-04-30)
-------------------

0.40.6 (2026-04-14)
-------------------

* Add RMW isolation fixture to enable discovery for ``rmw_zenoh_cpp`` tests (`#1216 <https://github.com/ros2/ros2cli/issues/1216>`_)
* Add support for fish (`#1211 <https://github.com/ros2/ros2cli/issues/1211>`_)
* Fix ``flake8`` (`#1215 <https://github.com/ros2/ros2cli/issues/1215>`_)

* Contributors: Michael Carlstrom, SPeak, Yuyuan Yuan

0.40.5 (2026-03-07)
-------------------
* Fix future flake8 regressions (`#1196 <https://github.com/ros2/ros2cli//issues/1196>`_)
* fix deprecated warning for action graph APIs. (`#1188 <https://github.com/ros2/ros2cli//issues/1188>`_)
* Enable always complete (`#1190 <https://github.com/ros2/ros2cli//issues/1190>`_)
* Add fzf-based interactive selection to ros2cli commands (`#1151 <https://github.com/ros2/ros2cli//issues/1151>`_)
* check for invalid ROS discovery configuration and print warning if ne… (`#1178 <https://github.com/ros2/ros2cli//issues/1178>`_)
* Contributors: David V. Lu!!, Michael Carlstrom, Tomoya Fujita, Tony Najjar

0.40.4 (2026-01-07)
-------------------

0.40.3 (2025-12-09)
-------------------
* skip history and depth check for rmw_connextdds. (`#1064 <https://github.com/ros2/ros2cli/issues/1064>`_)
* Remove importlib packages (`#1117 <https://github.com/ros2/ros2cli/issues/1117>`_)
* Contributors: Michael Carlstrom, Tomoya Fujita

0.40.2 (2025-11-18)
-------------------
* add verbose in service-info verb (`#916 <https://github.com/ros2/ros2cli//issues/916>`_)
* Fix handling of empty ROS_DOMAIN_ID in ros2cli (`#1112 <https://github.com/ros2/ros2cli//issues/1112>`_)
* Contributors: Minju, Lee, Scott K Logan

0.40.1 (2025-09-11)
-------------------
* fix: Also catch a TimeoutError (`#1092 <https://github.com/ros2/ros2cli/issues/1092>`_)
* Contributors: Kaju-Bubanja

0.40.0 (2025-07-29)
-------------------
* [ros2doctor] Add Action Report (`#1076 <https://github.com/ros2/ros2cli/issues/1076>`_)
* Use rmw_test_fixture to isolate ros2cli tests (`#1062 <https://github.com/ros2/ros2cli/issues/1062>`_)
* fix setuptools deprecations (`#1066 <https://github.com/ros2/ros2cli/issues/1066>`_)
* Add Service report similar to topic report (`#1059 <https://github.com/ros2/ros2cli/issues/1059>`_)
* Contributors: Michael Carlstrom, Scott K Logan, mosfet80

0.39.2 (2025-07-01)
-------------------
* Make sure to install py.typed files (`#1058 <https://github.com/ros2/ros2cli/issues/1058>`_)
* Contributors: Christophe Bedard

0.39.1 (2025-06-19)
-------------------
* Export Typing information (`#1041 <https://github.com/ros2/ros2cli/issues/1041>`_)
* move QoS methods from ros2topic.api to ros2cli.qos. (`#1053 <https://github.com/ros2/ros2cli/issues/1053>`_)
* Assert HistoryQoS in test_ros2cli_daemon (`#1040 <https://github.com/ros2/ros2cli/issues/1040>`_)
* remove add_subparsers from ros2cli. (`#1032 <https://github.com/ros2/ros2cli/issues/1032>`_)
* Contributors: Mario Domínguez López, Michael Carlstrom, Tomoya Fujita

0.39.0 (2025-04-25)
-------------------

0.38.0 (2025-04-25)
-------------------
* Allow zenoh tests to run with multicast (`#992 <https://github.com/ros2/ros2cli/issues/992>`_)
* Contributors: Michael Carroll

0.37.0 (2025-02-02)
-------------------
* Rename the test\_{daemon,direct}.py tests. (`#959 <https://github.com/ros2/ros2cli/issues/959>`_)
* Contributors: Chris Lalancette

0.36.1 (2024-12-20)
-------------------
* replace removeprefix with string slicing. (`#953 <https://github.com/ros2/ros2cli/issues/953>`_)
* Contributors: Tomoya Fujita

0.36.0 (2024-11-20)
-------------------
* Fix instability in the ros2 daemon. (`#947 <https://github.com/ros2/ros2cli/issues/947>`_)
* Drop dependency on python3-pkg-resources (`#946 <https://github.com/ros2/ros2cli/issues/946>`_)
* NodeStrategy supports node name argument. (`#941 <https://github.com/ros2/ros2cli/issues/941>`_)
* Contributors: Chris Lalancette, Scott K Logan, Tomoya Fujita

0.35.0 (2024-10-03)
-------------------

0.34.1 (2024-07-29)
-------------------
* Switch to using the rclpy.init context manager. (`#920 <https://github.com/ros2/ros2cli/issues/920>`_)
* Contributors: Chris Lalancette

0.34.0 (2024-06-17)
-------------------

0.33.0 (2024-04-26)
-------------------

0.32.0 (2024-04-16)
-------------------

0.31.2 (2024-03-27)
-------------------
* ros2cli.node.daemon : try getting fdsize from /proc for open fd limit (`#888 <https://github.com/ros2/ros2cli/issues/888>`_)
* Fix the SIGTERM handling in the ros2 daemon. (`#887 <https://github.com/ros2/ros2cli/issues/887>`_)
* Contributors: Chris Lalancette, akssri-sony

0.31.1 (2024-02-07)
-------------------

0.31.0 (2024-01-24)
-------------------
* Replace unmaintained `netifaces` library to avoid local wheel builds (`#875 <https://github.com/ros2/ros2cli/issues/875>`_)
* Contributors: Laurenz

0.30.1 (2023-12-26)
-------------------
* make handles not inheritable to prevent from blocking durning tab-completion (`#852 <https://github.com/ros2/ros2cli/issues/852>`_)
* Contributors: Chen Lihui

0.30.0 (2023-11-06)
-------------------
* Add ros2 service info (`#771 <https://github.com/ros2/ros2cli/issues/771>`_)
* Contributors: Minju, Lee

0.29.1 (2023-10-04)
-------------------
* catch ExternalShutdownException ros2cli main. (`#854 <https://github.com/ros2/ros2cli/issues/854>`_)
* Contributors: Tomoya Fujita

0.29.0 (2023-08-21)
-------------------
* Load a message/request/goal from standard input (`#844 <https://github.com/ros2/ros2cli/issues/844>`_)
* Contributors: ymd-stella

0.28.0 (2023-07-11)
-------------------
* Fix tests with get_type_description service and param present (`#838 <https://github.com/ros2/ros2cli/issues/838>`_)
* Add marshalling functions for rclpy.type_hash.TypeHash (rep2011) (`#816 <https://github.com/ros2/ros2cli/issues/816>`_)
* Contributors: Emerson Knapp, Hans-Joachim Krauch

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

0.24.1 (2023-04-12)
-------------------

0.24.0 (2023-04-11)
-------------------
* Set automatically_declare_parameters_from_overrides in DirectNode. (`#813 <https://github.com/ros2/ros2cli/issues/813>`_)
* Enable document generation using rosdoc2 (`#811 <https://github.com/ros2/ros2cli/issues/811>`_)
* Contributors: Chris Lalancette, Yadu

0.23.0 (2023-03-02)
-------------------
* Fix linters (`#808 <https://github.com/ros2/ros2cli/issues/808>`_)
* add timeout option for ros2param to find node. (`#802 <https://github.com/ros2/ros2cli/issues/802>`_)
* Contributors: Cristóbal Arroyo, Tomoya Fujita

0.22.0 (2023-02-14)
-------------------
* Save method list via connection check to XMLRPC server. (`#796 <https://github.com/ros2/ros2cli/issues/796>`_)
* ZSH argcomplete: call compinit only if needed (`#750 <https://github.com/ros2/ros2cli/issues/750>`_)
* Fix network aware node issue (`#785 <https://github.com/ros2/ros2cli/issues/785>`_)
* [rolling] Update maintainers - 2022-11-07 (`#776 <https://github.com/ros2/ros2cli/issues/776>`_)
* Contributors: Audrow Nash, Ivan Santiago Paunovic, Tomoya Fujita, mjbogusz

0.21.0 (2022-11-02)
-------------------

0.20.0 (2022-09-13)
-------------------
* XMLRPC server accepts request from all local IP addresses. (`#729 <https://github.com/ros2/ros2cli/issues/729>`_)
* Contributors: Tomoya Fujita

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

0.16.1 (2022-01-14)
-------------------

0.16.0 (2022-01-14)
-------------------
* Use try_shutdown() instead of shutdown() in DirectNode.__exit_\_() (`#683 <https://github.com/ros2/ros2cli/issues/683>`_)
* Contributors: Ivan Santiago Paunovic

0.15.0 (2021-11-18)
-------------------
* Update maintainers to Aditya Pande, Audrow Nash, and Michael Jeronimo (`#673 <https://github.com/ros2/ros2cli/issues/673>`_)
* Updated maintainers (`#670 <https://github.com/ros2/ros2cli/issues/670>`_)
* Reapply `#659 <https://github.com/ros2/ros2cli/issues/659>`_ (`#661 <https://github.com/ros2/ros2cli/issues/661>`_)
* Revert "Make the ros2cli output always line buffered (`#659 <https://github.com/ros2/ros2cli/issues/659>`_)" (`#660 <https://github.com/ros2/ros2cli/issues/660>`_)
* Make the ros2cli output always line buffered (`#659 <https://github.com/ros2/ros2cli/issues/659>`_)
* add uuid to ros2 daemon node name. (`#658 <https://github.com/ros2/ros2cli/issues/658>`_)
* Transfer daemon socket ownership on spawn. (`#652 <https://github.com/ros2/ros2cli/issues/652>`_)
* Add changelogs (`#635 <https://github.com/ros2/ros2cli/issues/635>`_)
* Contributors: Aditya Pande, Audrow Nash, Ivan Santiago Paunovic, Michel Hidalgo, Tomoya Fujita

0.14.0 (2021-04-26)
-------------------
* Ensure only one daemon can run at a time. (`#622 <https://github.com/ros2/ros2cli/issues/622>`_)
* Contributors: Michel Hidalgo

0.13.0 (2021-04-06)
-------------------

0.12.0 (2021-03-02)
-------------------
* Remove maintainer. (`#597 <https://github.com/ros2/ros2cli/issues/597>`_)
* Add option to support use_sim_time. (`#581 <https://github.com/ros2/ros2cli/issues/581>`_)
* Bugfix for `#563 <https://github.com/ros2/ros2cli/issues/563>`_. (`#570 <https://github.com/ros2/ros2cli/issues/570>`_)
* Add Audrow as a maintainer. (`#591 <https://github.com/ros2/ros2cli/issues/591>`_)
* Contributors: Audrow Nash, Claire Wang, Daisuke Sato, Tomoya Fujita

0.11.0 (2021-01-25)
-------------------
* Support Python 3.8-provided importlib.metadata. (`#585 <https://github.com/ros2/ros2cli/issues/585>`_)
* Contributors: Scott K Logan

0.10.1 (2020-12-08)
-------------------

0.10.0 (2020-11-02)
-------------------
* Update maintainers. (`#568 <https://github.com/ros2/ros2cli/issues/568>`_)
* Added dependency to python3-argcomplete to ros2cli. (`#564 <https://github.com/ros2/ros2cli/issues/564>`_)
* Remove use of pkg_resources from ros2cli. (`#537 <https://github.com/ros2/ros2cli/pull/537>`_)
* Contributors: Chris Lalancette, Claire Wang, Yoan Mollard

0.9.5 (2020-06-01)
------------------

0.9.4 (2020-05-26)
------------------

0.9.3 (2020-05-13)
------------------
* Fix new flake8 errors. (`#509 <https://github.com/ros2/ros2cli/issues/509>`_)
* Improve NodeStrategy to use the right node seamlessly. (`#499 <https://github.com/ros2/ros2cli/issues/499>`_)
* Contributors: Michel Hidalgo

0.9.2 (2020-05-08)
------------------
* Make test_daemon.py robust to discovery latency. (`#504 <https://github.com/ros2/ros2cli/issues/504>`_)
* Contributors: Michel Hidalgo

0.9.1 (2020-05-06)
------------------
* Add support for get_node_names_and_namespaces_with_enclaves. (`#501 <https://github.com/ros2/ros2cli/issues/501>`_)
* Contributors: Mikael Arguedas

0.9.0 (2020-04-29)
------------------
* Extend CLI daemon's API. (`#493 <https://github.com/ros2/ros2cli/issues/493>`_)
* More verbose test_flake8 error messages (same as `ros2/launch_ros#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Use f-string. (`#448 <https://github.com/ros2/ros2cli/issues/448>`_)
  * Use f-string
  * Remove unused variable
* Override parse_known_args for completion to work with partial argparse tree. (`#446 <https://github.com/ros2/ros2cli/issues/446>`_)
  * Override parse_known_args for completion to work with partial argparse tree
  * Fix completion of partial first level command
  * Fix spelling in comment
* Avoid passing None to rclpy.init. (`#433 <https://github.com/ros2/ros2cli/issues/433>`_)
  Otherwise, all CLI arguments will be parsed as ROS arguments, which can lead
  to rcl warnings or incorrect legacy remapping behavior.
  This change does not pass arguments to rclpy.init from any of the CLI
  tools, but it leaves the opportunity to do so in the future by setting the
  parser argument 'argv'. For example, we could take the remaining arguments
  and pass them to rclpy.init, similar to what is done in ros2run:
  https://github.com/ros2/ros2cli/blob/4c5d9327026ecb2ea10a16b3429908b4f6f64ca6/ros2run/ros2run/command/run.py#L51-L53
  Fixes `#336 <https://github.com/ros2/ros2cli/issues/336>`_.
* Fix linter warning about bad quotes. (`#438 <https://github.com/ros2/ros2cli/issues/438>`_)
* Pass argv to CommandExtension.add_arguments if available. (`#437 <https://github.com/ros2/ros2cli/issues/437>`_)
* Only load required entry points which improves the performance. (`#436 <https://github.com/ros2/ros2cli/issues/436>`_)
  * Extend API to exclude extensions from loading
  * Add add_subparsers_on_demand() function
  * Update all extensions to use the new API
  * Deprecate old API, add deprecation warnings
* Extend CLI daemon based features. (`#420 <https://github.com/ros2/ros2cli/issues/420>`_)
  * Extend CLI daemon ROS graph API support.
  * Add --no-daemon option for strategy nodes.
  * Drop redundant default for --no-daemon.
  * Make ROS graph API support complete.
* Contributors: Dirk Thomas, Jacob Perron, Michel Hidalgo

0.8.6 (2019-11-19)
------------------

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
* Contributors: Michael Carroll

0.8.3 (2019-10-23)
------------------
* 0.8.3
* Make daemon “reset” itself when the IP address changes. (`#284 <https://github.com/ros2/ros2cli/issues/284>`_)
* Contributors: Ivan Santiago Paunovic, Shane Loretz

0.8.2 (2019-10-08)
------------------
* 0.8.2
* Fix sourcing completion scripts in Debian package. (`#353 <https://github.com/ros2/ros2cli/issues/353>`_)
  * Fix sourcing completion scripts in Debian package
  * Fix path
* Contributors: Dirk Thomas

0.8.1 (2019-10-04)
------------------
* 0.8.1
* Contributors: Michael Carroll

0.8.0 (2019-09-26)
------------------
* Update setup.py version. (`#331 <https://github.com/ros2/ros2cli/issues/331>`_)
  Versions now match latest tag and package.xml.
* Install package manifest. (`#330 <https://github.com/ros2/ros2cli/issues/330>`_)
* Contributors: Dirk Thomas, Jacob Perron

0.7.4 (2019-05-29)
------------------
* Update help of --spin-time. (`#253 <https://github.com/ros2/ros2cli/issues/253>`_)
* Don't start parameter service in daemon. (`#251 <https://github.com/ros2/ros2cli/issues/251>`_)
* Fix sourcing argcomplete script in zsh. (`#243 <https://github.com/ros2/ros2cli/issues/243>`_)
* Contributors: Dirk Thomas

0.7.3 (2019-05-20)
------------------

0.7.2 (2019-05-08)
------------------
* Add xmllint linter test. (`#232 <https://github.com/ros2/ros2cli/issues/232>`_)
  * Add xmllint test to ament_python packages
  * Cover new packages as well
* Contributors: Mikael Arguedas

0.7.1 (2019-04-17)
------------------

0.7.0 (2019-04-14)
------------------
* Update logger.warn (deprecated) to logger.warning. (`#205 <https://github.com/ros2/ros2cli/issues/205>`_)
* Contributors: Dirk Thomas

0.6.3 (2019-02-08)
------------------
* Consistent node naming. (`#158 <https://github.com/ros2/ros2cli/issues/158>`_)
  * Support for easy integration with ros2 security features by starting CLI nodes with a consistent prefix.
  * Removing unneeded comment
  * Making DirectNode visible (removing hidden node prefix) to have consistent node naming for ros2cli.
  * Start all CLI nodes as hidden.
  * Shortening the default CLI node name prefix from '_ros2cli_node' to '_ros2cli'
  * Importing HIDDEN_NODE_PREFIX from rclpy, renaming CLI_NODE_NAME_PREFIX -> NODE_NAME_PREFIX.
  * Ros2node - Importing HIDDEN_NODE_PREFIX from rclpy
  * Linter fixes.
* Contributors: AAlon

0.6.2 (2018-12-12)
------------------

0.6.1 (2018-12-06)
------------------
* 0.6.1
  bump package.xml, setup.py and setup.cfg versions
* Contributors: Shane Loretz

0.6.0 (2018-11-19)
------------------
* Node name with namespace. (`#146 <https://github.com/ros2/ros2cli/issues/146>`_)
* Contributors: Dirk Thomas

0.5.4 (2018-08-20)
------------------

0.5.3 (2018-07-17)
------------------
* Check rmw identifier. (`#121 <https://github.com/ros2/ros2cli/issues/121>`_)
  * Daemin -> daemon
  * Check rmw implementation identifier before calling the daemon
  This allows to raise with an appropriate error message if the default rmw implementation is not installed on the system
  * Trailing spaces
* Contributors: Mikael Arguedas

0.5.2 (2018-06-28)
------------------

0.5.1 (2018-06-27 12:27)
------------------------

0.5.0 (2018-06-27 12:17)
------------------------
* Hide window of spawned daemon. (`#113 <https://github.com/ros2/ros2cli/issues/113>`_)
* Cancel timer before letting caller use the node to avoid spurious wakeups for consumers. (`#115 <https://github.com/ros2/ros2cli/issues/115>`_)
  * Cancel timer before letting caller use the node to avoid spurious wakeups for consumers
  * Make timer local and destroy it after use
* Use (bash)compinit for zsh completion. (`#102 <https://github.com/ros2/ros2cli/issues/102>`_)
* Add colcon.pkg file to source completion scripts. (`#101 <https://github.com/ros2/ros2cli/issues/101>`_)
* Add pytest markers to linter tests
* Ignore F841 from latest Pyflakes release. (`#93 <https://github.com/ros2/ros2cli/issues/93>`_)
* Source bash completion script from setup file. (`#84 <https://github.com/ros2/ros2cli/issues/84>`_)
  * Source bash completion script from setup file
  * Add zsh specific local_setup file
* Set zip_safe to avoid warning during installation. (`#83 <https://github.com/ros2/ros2cli/issues/83>`_)
* Use rmw agnostic daemon URL. (`#80 <https://github.com/ros2/ros2cli/issues/80>`_)
* Print full help when no command is passed. (`#81 <https://github.com/ros2/ros2cli/issues/81>`_)
* Fix import order. (`#79 <https://github.com/ros2/ros2cli/issues/79>`_)
* Contributors: Dirk Thomas, Mikael Arguedas

0.4.0 (2017-12-08)
------------------
* Merge pull request `#71 <https://github.com/ros2/ros2cli/issues/71>`_ from ros2/wait_until_daemon_has_started
  'daemon start' waits until it has been started before returning
* 'daemon start' waits until it has been started before returning
* Remove test_suite, add pytest as test_requires
* 0.0.3
* Merge pull request `#49 <https://github.com/ros2/ros2cli/issues/49>`_ from ros2/msg_stopping_daemon_diff_rmw
  add error message when trying to stop a daemon using a different rmw implementation
* Add error message when trying to stop a daemon using a different rmw implementation
* Merge pull request `#46 <https://github.com/ros2/ros2cli/issues/46>`_ from ros2/flake8_plugins
  update style to satisfy new flake8 plugins
* Update style to satisfy new flake8 plugins
* Implicitly inherit from object. (`#45 <https://github.com/ros2/ros2cli/issues/45>`_)
* 0.0.2
* Fix daemon verb
* Merge pull request `#38 <https://github.com/ros2/ros2cli/issues/38>`_ from ros2/add_daemon_command
  add daemon command with verbs status, start, stop
* Merge pull request `#33 <https://github.com/ros2/ros2cli/issues/33>`_ from ros2/improve_windows_daemon
  Improve windows daemon
* Add daemon command with verbs status, start, stop
* Use different cwd for daemon to prevent holding folder handle
* Detach daemon on Windows
* Add exec_depend on python3-pkg-resources. (`#30 <https://github.com/ros2/ros2cli/issues/30>`_)
* Merge pull request `#29 <https://github.com/ros2/ros2cli/issues/29>`_ from ros2/hide_help_from_completion
  hide help options from completion
* Hide help options from completion
* Merge pull request `#26 <https://github.com/ros2/ros2cli/issues/26>`_ from ros2/support_argcomplete_py3
  support python3-argcomplete
* Support python3-argcomplete
* Merge pull request `#15 <https://github.com/ros2/ros2cli/issues/15>`_ from ros2/various_fixes
  various fixes and improvements
* Various fixes and improvements
* Merge pull request `#11 <https://github.com/ros2/ros2cli/issues/11>`_ from ros2/daemon_rmw_impl
  update daemon to only handle local requests for matching rmw impl
* Update daemon to only handle requests from localhost
* Update daemon to only handle requests from matching rmw impl.
* Merge pull request `#7 <https://github.com/ros2/ros2cli/issues/7>`_ from ros2/zsh_argcomplete
  add argcomplete script for zsh
* Add argcomplete script for zsh
* Merge pull request `#5 <https://github.com/ros2/ros2cli/issues/5>`_ from ros2/pep257
  add pep257 tests
* Add pep257 tests
* Merge pull request `#1 <https://github.com/ros2/ros2cli/issues/1>`_ from ros2/initial_features
  Entry point, plugin system, daemon, existing tools
* Append pid / domain id to node names
* Add suffix to node name in daemon. (`#2 <https://github.com/ros2/ros2cli/issues/2>`_)
* Add linter tests
* Add rclpy node interface and xml-rpc based daemon
* Add argcomplete-based completion
* Add hidden extension commands
* Add ros2cli plugin system, interface for commands and verbs, and cli
* Contributors: Dirk Thomas, Mikael Arguedas, William Woodall
