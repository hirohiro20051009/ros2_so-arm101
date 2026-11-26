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
Read the exposure, gain and auto exposure of the RealSense node (parameters; S5 follow-up 6).

S5 (2026-11-25, in the evening) had 2-3 times the depth scatter of the tag (cam_std_z) of S4 (at
noon) and nothing in the record said why: the exposure is not set by the config (realsense.yaml),
so it is automatic, and what it chose was not recorded. This module only reads the parameters
(rcl_interfaces GetParameters); it never sets one. If they cannot be read the caller says so in
one line and goes on (the session is not stopped).
"""

# the parameters of the camera node (rs_launch.py names; the node is /camera/camera)
CAMERA_NODE = '/camera/camera'
PARAMETERS = ('rgb_camera.enable_auto_exposure', 'rgb_camera.exposure', 'rgb_camera.gain',
              'depth_module.enable_auto_exposure', 'depth_module.exposure', 'depth_module.gain')

# rcl_interfaces/ParameterType
_BOOL, _INTEGER, _DOUBLE = 1, 2, 3


def values_to_dict(names, values):
    """
    Return {name: value} of the parameter values that are a bool, an integer or a number.

    values: objects with type, bool_value, integer_value and double_value (ParameterValue). A
    parameter that is not set (type 0) or of another type is left out.
    """
    out = {}
    for name, value in zip(names, values):
        kind = getattr(value, 'type', 0)
        if kind == _BOOL:
            out[name] = bool(value.bool_value)
        elif kind == _INTEGER:
            out[name] = int(value.integer_value)
        elif kind == _DOUBLE:
            out[name] = float(value.double_value)
    return out


def exposure_line(found):
    """Return the one line for events.log: the exposure, the gain and the auto exposure."""
    def part(prefix, label):
        keys = [(k, found[prefix + k]) for k in ('enable_auto_exposure', 'exposure', 'gain')
                if prefix + k in found]
        if not keys:
            return None
        names = {'enable_auto_exposure': 'auto exposure', 'exposure': 'exposure', 'gain': 'gain'}
        return f'{label}: ' + ', '.join(f'{names[k]} {v}' for k, v in keys)

    parts = [p for p in (part('rgb_camera.', 'color'), part('depth_module.', 'depth')) if p]
    return 'camera exposure (read from the camera node): ' + '; '.join(parts)


def read_exposure(node, timeout):
    """
    Return (found, why): {parameter: value} of the camera node, or (None, the reason in a phrase).

    node: an rclpy node that is spinning when this is called (the same one that reads the tag).
    """
    try:
        import rclpy
        from rcl_interfaces.srv import GetParameters
        client = node.create_client(GetParameters, CAMERA_NODE + '/get_parameters')
        if not client.wait_for_service(timeout_sec=timeout):
            return None, f'the service {CAMERA_NODE}/get_parameters is not there'
        request = GetParameters.Request()
        request.names = list(PARAMETERS)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            return None, f'no answer within {timeout:.0f} s'
        found = values_to_dict(request.names, future.result().values)
        return (found, '') if found else (None, 'the camera node has none of the parameters')
    except Exception as exc:  # pylint: disable=broad-except
        return None, f'{type(exc).__name__}: {exc}'
