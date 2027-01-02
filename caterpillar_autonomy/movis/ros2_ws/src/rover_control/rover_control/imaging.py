"""Turn sensor_msgs/Image data into small RGB arrays the GUI can show (numpy only).

Works on any object with .width .height .step .encoding .data, so it is testable without ROS.
"""
import numpy as np


def _rows(msg, dtype, channels):
    """View msg.data as (height, width, channels), honouring the row padding in msg.step."""
    itemsize = np.dtype(dtype).itemsize
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    needed = msg.height * msg.step
    if raw.size < needed:
        raise ValueError('image data shorter than height*step')
    rows = raw[:needed].reshape(msg.height, msg.step)
    rows = rows[:, :msg.width * channels * itemsize]
    arr = rows.view(dtype).reshape(msg.height, msg.width, channels)
    return arr


def _stride(width, max_width):
    return max(1, int(np.ceil(width / float(max_width))))


def colorize_depth(depth_m, near=0.3, far=5.0):
    """Float metres (H, W) -> uint8 RGB (H, W, 3): blue = near, red = far, black = no reading."""
    valid = np.isfinite(depth_m) & (depth_m > near) & (depth_m < far)
    t = np.clip((np.where(valid, depth_m, far) - near) / (far - near), 0.0, 1.0)
    r = np.clip(1.5 - np.abs(4.0 * t - 3.0), 0.0, 1.0)
    g = np.clip(1.5 - np.abs(4.0 * t - 2.0), 0.0, 1.0)
    b = np.clip(1.5 - np.abs(4.0 * t - 1.0), 0.0, 1.0)
    rgb = (np.stack([r, g, b], axis=-1) * 255.0).astype(np.uint8)
    rgb[~valid] = 0
    return rgb


def image_to_rgb(msg, max_width=320):
    """Returns (rgb uint8 array, centre_depth_m or None) or None for unsupported encodings."""
    step = _stride(msg.width, max_width)
    enc = msg.encoding
    if enc in ('rgb8', 'bgr8'):
        arr = _rows(msg, np.uint8, 3)[::step, ::step]
        if enc == 'bgr8':
            arr = arr[:, :, ::-1]
        return np.ascontiguousarray(arr), None
    if enc == 'mono8':
        arr = _rows(msg, np.uint8, 1)[::step, ::step, 0]
        return np.ascontiguousarray(np.stack([arr] * 3, axis=-1)), None
    if enc in ('16UC1', '32FC1'):
        full = _rows(msg, np.uint16 if enc == '16UC1' else np.float32, 1)[:, :, 0]
        depth = full.astype(np.float32)
        if enc == '16UC1':
            depth /= 1000.0                         # millimetres -> metres
        centre = float(depth[depth.shape[0] // 2, depth.shape[1] // 2])
        centre = centre if np.isfinite(centre) and centre > 0 else None
        return colorize_depth(depth[::step, ::step]), centre
    return None


def rgb_to_ppm(rgb):
    """RGB array -> bytes of a binary PPM, which Tk's PhotoImage can load without PIL."""
    h, w, _ = rgb.shape
    return b'P6 %d %d 255\n' % (w, h) + rgb.tobytes()
