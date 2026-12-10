"""V4L2-supported capture profiles and their packaged inference sizes."""

from dataclasses import dataclass
import errno
import fcntl
import os
import struct


@dataclass(frozen=True)
class Resolution:
    id: str
    width: int
    height: int
    inference_size: int
    pixel_format: str = "MJPG"


PROFILES = (Resolution("480p", 640, 480, 320), Resolution("720p", 1280, 720, 480),
            Resolution("1080p", 1920, 1080, 640))


def supported_resolutions(device):
    """Enumerate discrete/stepwise modes; never advertise an unprobed preset.

    Linux UAPI: v4l2_fmtdesc (64 bytes), v4l2_frmsizeenum (44 bytes).
    https://docs.kernel.org/userspace-api/media/v4l/vidioc-enum-framesizes.html
    """
    descriptor = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    supported = {}
    try:
        index = 0
        while True:
            data = bytearray(64)
            struct.pack_into("II", data, 0, index, 1)  # VIDEO_CAPTURE
            try:
                fcntl.ioctl(descriptor, 0xc0405602, data)  # VIDIOC_ENUM_FMT
            except OSError as error:
                if error.errno == errno.EINVAL: break
                raise
            index += 1
            fmt = bytes(data[44:48]).decode("ascii", errors="replace")
            if fmt not in ("MJPG", "YUYV"): continue
            size_index = 0
            while True:
                size = bytearray(44)
                struct.pack_into("II", size, 0, size_index, struct.unpack_from("I", data, 44)[0])
                try:
                    fcntl.ioctl(descriptor, 0xc02c564a, size)  # VIDIOC_ENUM_FRAMESIZES
                except OSError as error:
                    if error.errno == errno.EINVAL: break
                    raise
                kind = struct.unpack_from("I", size, 8)[0]
                for profile in PROFILES:
                    if kind == 1:
                        matches = struct.unpack_from("II", size, 12) == (profile.width, profile.height)
                    elif kind in (2, 3):
                        low_w, high_w, step_w, low_h, high_h, step_h = struct.unpack_from("IIIIII", size, 12)
                        matches = (low_w <= profile.width <= high_w and low_h <= profile.height <= high_h
                                   and (profile.width - low_w) % max(1, step_w) == 0
                                   and (profile.height - low_h) % max(1, step_h) == 0)
                    else:
                        matches = False
                    if matches and (profile.id not in supported or fmt == "MJPG"):
                        supported[profile.id] = Resolution(profile.id, profile.width, profile.height, profile.inference_size, fmt)
                if kind != 1: break
                size_index += 1
    finally:
        os.close(descriptor)
    return [supported[p.id] for p in PROFILES if p.id in supported]
