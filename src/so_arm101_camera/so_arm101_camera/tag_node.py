# Copyright 2026 hiro
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
Read the tag parameters of the running apriltag node and compare them with tags.yaml.

Without a side the node does not stop: it silently uses 1.0 m, and every distance of the record
is wrong by a large factor. So a tool that records calls check() first: if the ids, frames or
sides that the node really has are not the ones computed from tags.yaml (or cannot be read), the
tool stops before it moves or writes anything. This module only reads (rcl_interfaces
GetParameters); it never sets a parameter.
"""

from . import tags as tg

NODE = '/apriltag'  # the name camera.launch.py gives apriltag_node
PARAMETERS = ('size', 'tag.ids', 'tag.frames', 'tag.sizes')
SIDE_TOLERANCE_M = 1e-9  # the sides are rounded to 1e-9 m by tags.py; a yaml number is exact

HOW_TO_FIX = ('start camera.launch.py with use_apriltag:=true again (it passes the ids, frames '
              'and sides of config/tags.yaml); an apriltag node that was started before the '
              'last change of tags.yaml, or by hand, has other values')

# rcl_interfaces/ParameterType
_DOUBLE, _INTEGER_ARRAY, _DOUBLE_ARRAY, _STRING_ARRAY = 3, 7, 8, 9


def values_to_dict(names, values):
    """
    Return {name: value} of the parameter values (a number, or a list of integers, numbers, text).

    values: objects with type and the *_value fields (ParameterValue). A parameter that is not
    set (type 0) or of another type is left out.
    """
    out = {}
    for name, value in zip(names, values):
        kind = getattr(value, 'type', 0)
        if kind == _DOUBLE:
            out[name] = float(value.double_value)
        elif kind == _INTEGER_ARRAY:
            out[name] = [int(v) for v in value.integer_array_value]
        elif kind == _DOUBLE_ARRAY:
            out[name] = [float(v) for v in value.double_array_value]
        elif kind == _STRING_ARRAY:
            out[name] = [str(v) for v in value.string_array_value]
    return out


def _same(expected, actual):
    if isinstance(expected, list):
        return (isinstance(actual, list) and len(actual) == len(expected)
                and all(_same(e, a) for e, a in zip(expected, actual)))
    if isinstance(expected, float):
        return isinstance(actual, float) and abs(actual - expected) <= SIDE_TOLERANCE_M
    return expected == actual


def mismatch(tags, actual):
    """Return '' if the node has what tags.yaml says, else one line: what differs, and the fix."""
    expected = tg.launch_parameters(tags)
    for name in PARAMETERS:
        if name not in actual:
            return (f'the apriltag node has no value for {name} (tags.yaml says '
                    f'{expected[name]}); {HOW_TO_FIX}')
        if not _same(expected[name], actual[name]):
            return (f'the apriltag node has {name} {actual[name]} but tags.yaml says '
                    f'{expected[name]}; {HOW_TO_FIX}')
    return ''


def not_readable(why):
    """Return the one line for a node that could not be asked."""
    return (f'the parameters of the apriltag node cannot be read ({why}); is camera.launch.py '
            f'running with use_apriltag:=true? {HOW_TO_FIX}')


def used_line(tags):
    """Return the line for events.log when the node has what tags.yaml says."""
    return ('apriltag node (read from the node, same as tags.yaml): '
            + '; '.join(tg.summary_lines(tags)))


def read_params(node, timeout):
    """
    Return (found, why): {parameter: value} of the apriltag node, or (None, the reason).

    node: an rclpy node that is spinning when this is called (the same one that reads the tag).
    """
    try:
        import rclpy
        from rcl_interfaces.srv import GetParameters
        client = node.create_client(GetParameters, NODE + '/get_parameters')
        if not client.wait_for_service(timeout_sec=timeout):
            return None, f'the service {NODE}/get_parameters is not there'
        request = GetParameters.Request()
        request.names = list(PARAMETERS)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            return None, f'no answer within {timeout:.0f} s'
        found = values_to_dict(request.names, future.result().values)
        return (found, '') if found else (None, 'the node has none of the parameters')
    except Exception as exc:  # pylint: disable=broad-except
        return None, f'{type(exc).__name__}: {exc}'


def check(node, tags, timeout):
    """
    Return (reason, found, line): reason is '' if the node has what tags.yaml says.

    reason is one line when it differs or cannot be read (the caller stops). found is what the
    node has (None if unreadable); line is the line for events.log (only when reason is '').
    """
    found, why = read_params(node, timeout)
    if found is None:
        return not_readable(why), None, ''
    reason = mismatch(tags, found)
    return reason, found, ('' if reason else used_line(tags))
