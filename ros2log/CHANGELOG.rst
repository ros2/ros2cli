^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2log
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.44.0 (2026-12-23)
-------------------
* ros2log: fix the output options of watch (`#1443 <https://github.com/ros2/ros2cli/issues/1443>`_)
  - `--level` only accepted the levels in upper case, while `ros2 log
  set` also accepts them in lower case. Both cases are now accepted.
  - The levels were colored even when the output was not a terminal,
  e.g. when redirected to a file. They are now only colored on a
  terminal.
  - Print the --debug messages on stderr.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01TwQfZpRn7cjY66P7jMGHwb
* ros2log: say which node was not found (`#1444 <https://github.com/ros2/ros2cli/issues/1444>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add rosdoc2 documentation for ros2log (`#1442 <https://github.com/ros2/ros2cli/issues/1442>`_)
  Claude-Session: https://claude.ai/code/session_01TwQfZpRn7cjY66P7jMGHwb
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Alejandro Hernández Cordero

0.43.0 (2026-12-09)
-------------------

0.42.2 (2026-11-03)
-------------------

0.42.1 (2026-10-23)
-------------------
* added --log-level as alias for --level in ros2 log watch. Aligns ros2… (`#1308 <https://github.com/ros2/ros2cli//issues/1308>`_)
* Add --filter alias to ros2 log watch (`#1313 <https://github.com/ros2/ros2cli//issues/1313>`_)
* Remove unused main args from test fixtures (`#1299 <https://github.com/ros2/ros2cli//issues/1299>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#1297 <https://github.com/ros2/ros2cli//issues/1297>`_)
* Contributors: Danil Belov, Ishaan Mavinkurve, Michael Carroll, William Li

0.42.0 (2026-09-01)
-------------------
* ros2log new package introduction (`#1217 <https://github.com/ros2/ros2cli/issues/1217>`_)
  * 1st draft bring up for "ros2 log watch" sub-command.
  clean up the package and implementation.
  fix ros2log test_watch.py.
  support QoS configuration argument for ros2 log watch.
  Call content filtering API for logger name and level if available.
  add test_cli.py to test "ros2 log watch".
  remove ros2log/README.md.
  :construction: add list subcommand
  bug: fix test
  :recycle: delete non-necessary fixture node for test
  :bug: fix to print one by one
  support "ros2 log levels".
  :zap: add get and set subcommand
  :bug: align logger's initial state during test
  FIX: add sleep to reduce cpu consumption
  FIX: rewrite waiting acync process
  :FIX: delete --include-hidden-nodes option
  FIX: import from api
  FIX: add ValueError when empty string is inputted in get_absolute_node_name
  * fix copyright year
  * fix to destroy clients
  * fix to remove dependencies
  * add missing dependencies
  * fix type annotation
  * add type hints to node
  * Update ros2log/ros2log/verb/watch.py
  Co-authored-by: Alejandro Hernández Cordero <ahcorde@gmail.com>
  * Update ros2log/ros2log/verb/watch.py
  Co-authored-by: Alejandro Hernández Cordero <ahcorde@gmail.com>
  * Update ros2log/ros2log/verb/watch.py
  Co-authored-by: Alejandro Hernández Cordero <ahcorde@gmail.com>
  * Update ros2log/ros2log/api/__init_\_.py
  Co-authored-by: Alejandro Hernández Cordero <ahcorde@gmail.com>
  * add checking negative timeout_sec
  * LogWatcher constructor should raise the exception instead of sys.exit().
  * address copilot review comments.
  * address review comments.
  ---------
  Co-authored-by: Tomoya Fujita <Tomoya.Fujita@sony.com>
  Co-authored-by: Decwest <fumiyaonishi1016@gmail.com>
  Co-authored-by: Alejandro Hernández Cordero <ahcorde@gmail.com>
* Contributors: Tomoya Fujita
