from types import SimpleNamespace

import numpy as np
import pytest

from rover_control.imaging import colorize_depth, image_to_rgb, rgb_to_ppm


def msg(encoding, array, pad=0):
    h, w = array.shape[:2]
    raw = np.ascontiguousarray(array).tobytes()
    row = len(raw) // h
    if pad:
        raw = b''.join(raw[i * row:(i + 1) * row] + b'\x00' * pad for i in range(h))
    return SimpleNamespace(width=w, height=h, step=row + pad, encoding=encoding, data=raw)


def test_rgb_and_bgr():
    img = np.zeros((4, 6, 3), np.uint8)
    img[..., 0] = 200                                   # R in rgb8
    out, centre = image_to_rgb(msg('rgb8', img))
    assert out.shape == (4, 6, 3) and out[0, 0].tolist() == [200, 0, 0] and centre is None
    out, _ = image_to_rgb(msg('bgr8', img))
    assert out[0, 0].tolist() == [0, 0, 200]            # channels swapped to RGB


def test_row_padding_is_ignored():
    img = np.arange(4 * 5 * 3, dtype=np.uint8).reshape(4, 5, 3)
    out, _ = image_to_rgb(msg('rgb8', img, pad=7))
    assert np.array_equal(out, img)


def test_large_images_are_shrunk():
    img = np.zeros((480, 640, 3), np.uint8)
    out, _ = image_to_rgb(msg('rgb8', img), max_width=224)
    assert out.shape[1] <= 224 and out.shape[0] <= 160


def test_mono8():
    img = np.full((3, 3), 90, np.uint8)
    out, _ = image_to_rgb(msg('mono8', img))
    assert out.shape == (3, 3, 3) and set(out.ravel().tolist()) == {90}


def test_depth_16uc1_millimetres_and_centre():
    depth = np.full((6, 8), 1500, np.uint16)            # 1.5 m everywhere
    out, centre = image_to_rgb(msg('16UC1', depth))
    assert centre == pytest.approx(1.5)
    assert out.shape == (6, 8, 3) and out.any()


def test_depth_32fc1_metres_with_invalid_pixels():
    depth = np.full((4, 4), 2.0, np.float32)
    depth[0, 0] = np.nan
    depth[1, 1] = 0.0
    out, centre = image_to_rgb(msg('32FC1', depth))
    assert centre == pytest.approx(2.0)
    assert out[0, 0].tolist() == [0, 0, 0] and out[1, 1].tolist() == [0, 0, 0]     # no reading = black


def test_depth_colours_run_blue_to_red():
    near = colorize_depth(np.full((1, 1), 0.4, np.float32))[0, 0]
    far = colorize_depth(np.full((1, 1), 4.9, np.float32))[0, 0]
    assert near[2] > near[0] and far[0] > far[2]


def test_unsupported_and_truncated():
    assert image_to_rgb(msg('bayer_rggb8', np.zeros((2, 2), np.uint8))) is None
    broken = msg('rgb8', np.zeros((4, 4, 3), np.uint8))
    broken.data = broken.data[:10]
    with pytest.raises(ValueError):
        image_to_rgb(broken)


def test_ppm_header():
    ppm = rgb_to_ppm(np.zeros((2, 3, 3), np.uint8))
    assert ppm.startswith(b'P6 3 2 255\n') and len(ppm) == len(b'P6 3 2 255\n') + 18
