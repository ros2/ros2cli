^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ros2cli_test_interfaces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.40.12 (2026-12-23)
--------------------
* Remove ADD_LINTER_TESTS from generated-code lint on interface packages (`#1343 <https://github.com/ros2/ros2cli/issues/1343>`_) (`#1466 <https://github.com/ros2/ros2cli/issues/1466>`_)
  rosidl_generate_interfaces(... ADD_LINTER_TESTS) makes the generator
  lint its own generated C/C++/Python message bindings (cpplint,
  cppcheck, uncrustify, mypy) as part of every colcon test run of this
  package. That check belongs to the generator test suite
  (ros2/rosidl rosidl_generator_tests), which exists to catch style
  regressions in the generator itself - it is not actionable from an
  interface package, since any failure here is a rosidl bug, not
  something this package can fix.
  On CI dashboards this shows up as a large, mostly-fixed chunk of test
  wall-clock time spent relinting generated code on every build,
  disproportionately so on Windows where each lint invocation is a
  separate subprocess spawn. See
  https://github.com/mjcarroll/ros-project-management/issues/19 for the
  measurements.
  (cherry picked from commit 263532ff00ca8ee111b39ef8056293ee28c7cc7b)
* Contributors: Michael Carroll

0.40.11 (2026-12-07)
--------------------

0.40.10 (2026-10-23)
--------------------

0.40.9 (2026-09-01)
-------------------

0.40.8 (2026-07-15)
-------------------
* Update template to use c17 and c++20 (`#1221 <https://github.com/ros2/ros2cli//issues/1221>`_) (`#1228 <https://github.com/ros2/ros2cli//issues/1228>`_)
* Contributors: mergify[bot]

0.40.7 (2026-04-30)
-------------------

0.40.5 (2026-03-07)
-------------------

0.40.4 (2026-01-07)
-------------------

0.40.3 (2025-12-09)
-------------------

0.40.2 (2025-11-18)
-------------------

0.40.1 (2025-09-11)
-------------------

0.40.0 (2025-07-29)
-------------------
* fix cmake deprecation (`#1082 <https://github.com/ros2/ros2cli/issues/1082>`_)
* Contributors: mosfet80

0.39.2 (2025-07-01)
-------------------

0.39.1 (2025-06-19)
-------------------

0.39.0 (2025-04-25)
-------------------

0.38.0 (2025-04-25)
-------------------

0.37.0 (2025-02-02)
-------------------

0.36.1 (2024-12-20)
-------------------

0.36.0 (2024-11-20)
-------------------

0.35.0 (2024-10-03)
-------------------

0.34.1 (2024-07-29)
-------------------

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
* Update to C++17 (`#848 <https://github.com/ros2/ros2cli/issues/848>`_)
* Contributors: Chris Lalancette

0.28.0 (2023-07-11)
-------------------

0.27.0 (2023-06-07)
-------------------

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
* Remove action_msgs dependency (`#743 <https://github.com/ros2/ros2cli/issues/743>`_)
* Contributors: Jacob Perron

0.19.0 (2022-04-29)
-------------------

0.18.3 (2022-04-08)
-------------------

0.18.2 (2022-03-30)
-------------------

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

0.15.0 (2021-11-18)
-------------------
* Update maintainers to Aditya Pande, Audrow Nash, and Michael Jeronimo (`#673 <https://github.com/ros2/ros2cli/issues/673>`_)
* Updated maintainers (`#670 <https://github.com/ros2/ros2cli/issues/670>`_)
* Add changelogs (`#635 <https://github.com/ros2/ros2cli/issues/635>`_)
* Contributors: Aditya Pande, Audrow Nash, Ivan Santiago Paunovic

0.14.0 (2021-04-26)
-------------------

0.13.0 (2021-04-06)
-------------------

0.12.0 (2021-03-02)
-------------------
* Remove maintainer. (`#597 <https://github.com/ros2/ros2cli/issues/597>`_)
* Add Audrow as a maintainer. (`#591 <https://github.com/ros2/ros2cli/issues/591>`_)
* Contributors: Audrow Nash, Claire Wang

0.11.0 (2021-01-25)
-------------------
* Make ros2cli_test_interfaces version equal to other packages.
* Remove ros2interface test dependencies on builtin interface. (`#579 <https://github.com/ros2/ros2cli/issues/579>`_)
* Contributors: Audrow Nash, Chris Lalancette

0.10.1 (2020-12-08)
-------------------

0.10.0 (2020-11-02)
-------------------

0.9.5 (2020-06-01)
------------------

0.9.4 (2020-05-26)
------------------

0.9.3 (2020-05-13)
------------------

0.9.2 (2020-05-08)
------------------

0.9.1 (2020-05-06)
------------------

0.9.0 (2020-04-29)
------------------

0.8.6 (2019-11-19)
------------------

0.8.5 (2019-11-14)
------------------

0.8.4 (2019-11-13)
------------------

0.8.3 (2019-10-23)
------------------

0.8.2 (2019-10-08)
------------------

0.8.1 (2019-10-04)
------------------

0.8.0 (2019-09-26)
------------------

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
