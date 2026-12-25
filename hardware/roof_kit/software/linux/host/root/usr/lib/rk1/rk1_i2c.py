# SPDX-License-Identifier: Apache-2.0
"""I2C transfers over /dev/i2c-N without other packages. Numbers from linux/i2c.h and linux/i2c-dev.h."""
import ctypes
import fcntl
import os

I2C_M_RD = 0x0001
I2C_RDWR = 0x0707
I2C_MAX = 2             # messages in one transfer here


class Msg(ctypes.Structure):
    _fields_ = [('addr', ctypes.c_uint16), ('flags', ctypes.c_uint16), ('len', ctypes.c_uint16), ('buf', ctypes.c_void_p)]


class Rdwr(ctypes.Structure):
    _fields_ = [('msgs', ctypes.POINTER(Msg)), ('nmsgs', ctypes.c_uint32)]


class Bus:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_CLOEXEC)

    def transfer(self, addr, out, count=0):
        """Writes out, then reads count bytes after a repeated start. OSError if a device does not answer."""
        w, r = ctypes.create_string_buffer(bytes(out), max(1, len(out))), ctypes.create_string_buffer(max(1, count))
        msgs = (Msg * I2C_MAX)()
        n = 0
        if out or not count:
            msgs[n] = Msg(addr, 0, len(out), ctypes.addressof(w))
            n += 1
        if count:
            msgs[n] = Msg(addr, I2C_M_RD, count, ctypes.addressof(r))
            n += 1
        fcntl.ioctl(self.fd, I2C_RDWR, Rdwr(msgs, n))
        return r.raw[:count]

    def close(self):
        os.close(self.fd)
