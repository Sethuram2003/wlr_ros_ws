"""Command-line conveniences (pure Python: tested without ROS)."""

from __future__ import annotations

PARAMETERS = ('transport', 'host', 'port', 'phone', 'namespace', 'publish_tf', 'publish_pointcloud',
              'pointcloud_stride', 'reconnect_period', 'tts_rate', 'log_period', 'display_jpeg_quality')


def shorthand_args(argv: list[str], names=PARAMETERS) -> list[str]:
    """`phone_bridge host:=1.2.3.4` and `phone_bridge -p host:=1.2.3.4` (without --ros-args) mean
    `phone_bridge --ros-args -p host:=1.2.3.4`; everything else is passed on unchanged."""
    cut = argv.index('--ros-args') if '--ros-args' in argv else len(argv)
    head, ros = argv[:cut], argv[cut:]
    keep, params = [], []
    i = 0
    while i < len(head):
        a = head[i]
        nxt = head[i + 1] if i + 1 < len(head) else ''
        if i > 0 and a in ('-p', '--param') and nxt.split(':=', 1)[0] in names and ':=' in nxt:
            params.append(nxt)
            i += 2
            continue
        if i > 0 and ':=' in a and a.split(':=', 1)[0] in names:
            params.append(a)
        else:
            keep.append(a)
        i += 1
    if not params:
        return argv
    return keep + ['--ros-args'] + [x for p in params for x in ('-p', p)] + ros
