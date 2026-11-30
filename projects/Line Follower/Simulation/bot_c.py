#!/usr/bin/env python3
"""
bot_c.py -- drop-in replacement for bot.Bot that runs the C++ core from
arduino/bot/bot_core.h (the code that is uploaded to the Arduino Nano).

    python3 tester.py --all --bot c            # score the Arduino code in the simulator
    python3 tester.py --all --bot c --bot-hz 1000   # ... at the Nano's loop rate

The shared library is rebuilt automatically when bot_core.h or core_shim.cpp change.
"""
import ctypes
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
CORE_H = os.path.join(HERE, "..", "arduino", "bot", "bot_core.h")
SHIM = os.path.join(HERE, "core_shim.cpp")
LIB = os.path.join(HERE, "libbotcore.so")

_lib = None
_LOGCB = ctypes.CFUNCTYPE(None, ctypes.c_char_p)


def _load():
    global _lib
    if _lib is not None:
        return _lib
    if (not os.path.exists(LIB) or os.path.getmtime(LIB) < max(os.path.getmtime(CORE_H), os.path.getmtime(SHIM))):
        subprocess.check_call(["g++", "-O2", "-Wall", "-shared", "-fPIC", "-o", LIB, SHIM])
    lib = ctypes.CDLL(LIB)
    lib.bot_new.restype = ctypes.c_void_p
    lib.bot_free.argtypes = [ctypes.c_void_p]
    lib.bot_set_log.argtypes = [ctypes.c_void_p, _LOGCB]
    lib.bot_new_run.argtypes = [ctypes.c_void_p]
    lib.bot_led.argtypes = [ctypes.c_void_p]
    lib.bot_state.argtypes = [ctypes.c_void_p]
    lib.bot_nodes.argtypes = [ctypes.c_void_p]
    lib.bot_edges.argtypes = [ctypes.c_void_p]
    lib.bot_time.argtypes = [ctypes.c_void_p]
    lib.bot_time.restype = ctypes.c_float
    lib.bot_set_pivot_rates.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float)]
    lib.bot_get_pivot_rates.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float)]
    lib.bot_pivot_cal_start.argtypes = [ctypes.c_void_p]
    lib.bot_pivot_cal_step.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_float, ctypes.POINTER(ctypes.c_float)]
    lib.bot_pivot_cal_step.restype = ctypes.c_int
    lib.bot_update.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint8), ctypes.c_float,
                               ctypes.POINTER(ctypes.c_float)]
    _lib = lib
    return lib


class Bot:
    """Same interface as bot.Bot: update(7 sensors) -> (Left_Wheel, Right_Wheel), new_run(), led, log."""

    def __init__(self, loop_hz=3000, debug=False):
        self._lib = _load()
        self.dt = 1.0 / loop_hz
        self.debug = debug
        self.log = []
        self._b = self._lib.bot_new()
        self._on = (ctypes.c_uint8 * 7)()
        self._out = (ctypes.c_float * 2)()
        self._cb = _LOGCB(self._on_log)           # keep a reference or ctypes frees it
        if debug:
            self._lib.bot_set_log(self._b, self._cb)

    def _on_log(self, msg):
        self.log.append(f"{self._lib.bot_time(self._b):7.2f}s  {msg.decode(errors='replace')}")

    @property
    def led(self):
        return bool(self._lib.bot_led(self._b))

    @property
    def n_nodes(self):
        return self._lib.bot_nodes(self._b)

    @property
    def n_edges(self):
        return self._lib.bot_edges(self._b)

    def new_run(self):
        self._lib.bot_new_run(self._b)

    # ---- pivot calibration (the bot spins on a straight line and times two line crossings)
    def pivot_cal_start(self):
        self._lib.bot_pivot_cal_start(self._b)

    def pivot_cal_step(self, centre_on, dt):
        """-> (running, Left_Wheel, Right_Wheel)"""
        out = (ctypes.c_float * 2)()
        run = self._lib.bot_pivot_cal_step(self._b, 1 if centre_on else 0, dt, out)
        return bool(run), out[0], out[1]

    @property
    def pivot_rates(self):
        out = (ctypes.c_float * 4)()
        self._lib.bot_get_pivot_rates(self._b, out)
        return list(out)

    def update(self, LSen_Edge, LSen_2, LSen_1, CentSen, RSen_1, RSen_2, RSen_Edge):
        on = self._on
        on[0], on[1], on[2], on[3] = LSen_Edge, LSen_2, LSen_1, CentSen
        on[4], on[5], on[6] = RSen_1, RSen_2, RSen_Edge
        self._lib.bot_update(self._b, on, self.dt, self._out)
        return self._out[0], self._out[1]

    def __del__(self):
        try:
            self._lib.bot_free(self._b)
        except Exception:
            pass


if __name__ == "__main__":
    b = Bot(debug=True)
    print(b.update(False, False, False, False, False, False, False), b.led)
