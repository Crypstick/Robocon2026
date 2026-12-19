"""Stands in for the XInput package when sim/host.py runs the controller script for a phone player: the pad is their
phone. sim/host.py sends the phone's pad here (UDP on 127.0.0.1, ROBOCON_PAD_PORT) as it changes and a few times a
second while it doesn't. When nothing has come for PAD_RELEASED_AFTER seconds everything counts as let go."""
import json
import os
import socket
import threading
import time

__all__ = ["XInputNotConnectedError", "XInputBadArgumentError", "get_connected", "get_state", "get_button_values",
           "get_trigger_values", "get_thumb_values", "set_vibration", "set_deadzone", "DEADZONE_LEFT_THUMB",
           "DEADZONE_RIGHT_THUMB", "DEADZONE_TRIGGER", "DEADZONE_DEFAULT"]

DEADZONE_LEFT_THUMB, DEADZONE_RIGHT_THUMB, DEADZONE_TRIGGER, DEADZONE_DEFAULT = 0, 1, 2, -1

BUTTONS = ("DPAD_UP", "DPAD_DOWN", "DPAD_LEFT", "DPAD_RIGHT", "START", "BACK", "LEFT_THUMB", "RIGHT_THUMB",
           "LEFT_SHOULDER", "RIGHT_SHOULDER", "A", "B", "X", "Y")
PAD_RELEASED_AFTER = float(os.environ.get("ROBOCON_PAD_RELEASED_AFTER", "0.5"))
RELEASED = {"buttons": [], "lt": 0.0, "rt": 0.0, "lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}


class XInputNotConnectedError(Exception):
    pass


class XInputBadArgumentError(Exception):
    pass


_pad, _heard = dict(RELEASED), -1e9
_trigger_deadzone = 30 / 255      # XInput's own default (XINPUT_GAMEPAD_TRIGGER_THRESHOLD)


def _clamp(v, lo):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return 0.0
    return min(1.0, max(lo, v)) if v == v else 0.0


def _listen(port):
    global _pad, _heard
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    while True:
        try:
            pad = json.loads(sock.recv(4096))
            _pad = {"buttons": [b for b in pad.get("buttons", []) if b in BUTTONS],
                    **{k: _clamp(pad.get(k), 0.0) for k in ("lt", "rt")},
                    **{k: _clamp(pad.get(k), -1.0) for k in ("lx", "ly", "rx", "ry")}}
            _heard = time.monotonic()
        except (OSError, ValueError, AttributeError):
            time.sleep(0.01)


threading.Thread(target=_listen, args=(int(os.environ["ROBOCON_PAD_PORT"]),), daemon=True).start()


def get_connected():
    return True, False, False, False


def get_state(user_index=0):
    if user_index != 0:
        raise XInputNotConnectedError("only pad 0 (the phone) is here")
    return _pad if time.monotonic() - _heard < PAD_RELEASED_AFTER else RELEASED


def get_button_values(state):
    return {name: name in state["buttons"] for name in BUTTONS}


def get_trigger_values(state):
    dz = _trigger_deadzone
    return tuple(0.0 if v <= dz else (v - dz) / (1 - dz) for v in (state["lt"], state["rt"]))


def get_thumb_values(state):
    return (state["lx"], state["ly"]), (state["rx"], state["ry"])


def set_vibration(user_index, left_speed, right_speed):
    pass


def set_deadzone(dzone, value):
    """Only the trigger deadzone (0..255) matters here: the phone's sticks have no drift to hide."""
    global _trigger_deadzone
    if dzone == DEADZONE_TRIGGER:
        _trigger_deadzone = (30 if value == DEADZONE_DEFAULT else value) / 255
