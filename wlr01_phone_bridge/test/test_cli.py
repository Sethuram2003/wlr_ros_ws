from wlr01_phone_bridge.cli import shorthand_args


def test_proper_ros_args_untouched():
    argv = ['phone_bridge', '--ros-args', '-p', 'host:=1.2.3.4']
    assert shorthand_args(argv) == argv


def test_dash_p_without_ros_args():
    assert shorthand_args(['phone_bridge', '-p', 'host:=100.123.140.62']) == [
        'phone_bridge', '--ros-args', '-p', 'host:=100.123.140.62']


def test_bare_assignment_and_existing_ros_section():
    argv = ['x', 'transport:=usb', '--ros-args', '-r', '__node:=pb']
    assert shorthand_args(argv) == ['x', '--ros-args', '-p', 'transport:=usb', '--ros-args', '-r', '__node:=pb']


def test_unknown_names_left_alone():
    argv = ['x', 'foo:=1', '-p', 'bar:=2']
    assert shorthand_args(argv) == argv


def test_other_parameter_names():
    names = ('source', 'fps')
    assert shorthand_args(['d', 'source:=0', 'fps:=30'], names) == ['d', '--ros-args', '-p', 'source:=0', '-p', 'fps:=30']
