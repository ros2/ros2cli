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


from geometry_msgs.msg import Point
from ros2topic.filter_expression import compile_filter
from ros2topic.verb.echo import EchoVerb
from std_msgs.msg import Int32MultiArray

INFO = {
    'source_timestamp': 1,
    'received_timestamp': 2,
    'publication_sequence_number': 3,
    'reception_sequence_number': None,
    'publisher_gid': {'implementation_identifier': 'rmw', 'data': b'\x01,\x02'},
}


def make_echo(fields=(), filter_expr=None, csv=False, include_message_info=False):
    echo = EchoVerb()
    echo.fields_list = [field.split('.') for field in fields]
    echo.filter_fn = compile_filter(filter_expr) if filter_expr else None
    echo.csv = csv
    echo.include_message_info = include_message_info
    echo.truncate_length = 128
    echo.no_arr = False
    echo.no_str = False
    echo.flow_style = False
    echo.once = False
    echo.future = None
    echo.clear_screen = False
    return echo


def test_filter_with_several_fields(capsys):
    echo = make_echo(fields=['x', 'y', 'z'], filter_expr='m > 2.5')
    echo._subscriber_callback(Point(x=1.0, y=2.0, z=3.0), INFO)
    assert capsys.readouterr().out == '3.0\n---\n'


def test_filter_with_several_fields_no_match(capsys):
    echo = make_echo(fields=['x', 'y'], filter_expr='m > 5')
    echo._subscriber_callback(Point(x=1.0, y=2.0, z=3.0), INFO)
    assert capsys.readouterr().out == ''


def test_array_field(capsys):
    echo = make_echo(fields=['data'])
    echo._subscriber_callback(Int32MultiArray(data=[10, 20, 30]), INFO)
    assert capsys.readouterr().out == '[10, 20, 30]\n---\n'


def test_csv_with_message_info(capsys):
    echo = make_echo(csv=True, include_message_info=True)
    echo._subscriber_callback(Point(x=1.0, y=2.0, z=3.0), INFO)
    assert capsys.readouterr().out == '1,2,3,None,1.0,2.0,3.0\n'


def test_csv_with_primitive_field(capsys):
    echo = make_echo(fields=['x'], csv=True)
    echo._subscriber_callback(Point(x=1.0, y=2.0, z=3.0), INFO)
    assert capsys.readouterr().out == '1.0\n'


def test_csv_with_array_field_and_message_info(capsys):
    echo = make_echo(fields=['data'], csv=True, include_message_info=True)
    echo._subscriber_callback(Int32MultiArray(data=[10, 20, 30]), INFO)
    assert capsys.readouterr().out == '1,2,3,None,10,20,30\n'
