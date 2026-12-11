# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import argparse
from unittest.mock import patch
import warnings

import pytest

from ros2doctor.api import DoctorCheck
from ros2doctor.api import Result
from ros2doctor.api import run_checks
from ros2doctor.api.package import _base_version
from ros2doctor.api.package import compare_versions
from ros2doctor.command.doctor import DoctorCommand


class PassingCheck(DoctorCheck):

    def category(self):
        return 'passing'

    def check(self):
        return Result()


class RaisingCheck(DoctorCheck):

    def category(self):
        return 'raising'

    def check(self):
        raise RuntimeError('no network')


class FakeEntryPoint:

    def __init__(self, name, cls):
        self.name = name
        self._cls = cls

    def load(self):
        return self._cls


class FakeEntryPoints:

    def __init__(self, entry_points):
        self._entry_points = entry_points

    def select(self, group):
        return self._entry_points if group == 'ros2doctor.checks' else []

    def get(self, group, default):
        return self._entry_points if group == 'ros2doctor.checks' else default


def _run_checks_with(*checks):
    entry_points = FakeEntryPoints([FakeEntryPoint(c.__name__, c) for c in checks])
    with patch('ros2doctor.api.metadata.entry_points', return_value=entry_points):
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            return run_checks()


def test_run_checks_counts_a_check_that_raises_as_failed():
    fail_categories, fail, total = _run_checks_with(PassingCheck, RaisingCheck)
    assert (fail_categories, fail, total) == ({'raising'}, 1, 2)


def test_run_checks_all_passing():
    assert _run_checks_with(PassingCheck) == (set(), 0, 1)


def test_compare_versions_skips_invalid_versions():
    result = Result()
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always')
        compare_versions(
            result,
            {'bad_local': 'not-a-version', 'bad_latest': '1.0.0', 'old': '1.0.0'},
            {'bad_local': '1.0.0', 'bad_latest': 'not-a-version', 'old': '1.1.0'})
    messages = [str(w.message) for w in caught]
    assert "Failed to parse local version 'not-a-version' of package 'bad_local'" in messages
    assert "Failed to parse latest version 'not-a-version' of package 'bad_latest'" in messages
    assert result.warning == 1


@pytest.mark.parametrize('local, latest, warning', [
    ('0.9.0', '0.10.0', 1),
    ('0.10.0', '0.9.0', 0),
    ('1.2.3', '1.2.3', 0),
])
def test_compare_versions_compares_numerically(local, latest, warning):
    result = Result()
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        compare_versions(result, {'pkg': local}, {'pkg': latest})
    assert result.warning == warning


def test_base_version_keeps_invalid_versions():
    assert _base_version('1.2.3rc1') == '1.2.3'
    assert _base_version('not-a-version') == 'not-a-version'


@pytest.mark.parametrize('fail, exit_code', [(0, 0), (1, 1)])
def test_doctor_exit_code(fail, exit_code, capsys):
    args = argparse.Namespace(
        report=False, report_failed=False, include_warnings=False, exclude_packages=False)
    categories = {'topic'} if fail else set()
    with patch('ros2doctor.command.doctor.run_checks', return_value=(categories, fail, 4)):
        assert DoctorCommand().main(parser=None, args=args) == exit_code
