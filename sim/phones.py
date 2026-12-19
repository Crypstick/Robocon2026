"""The phone players' side of sim/host.py: the page their phones open (sim/pad/phone.html) and what their pads send.

A phone picks a free team, then sends its pad (buttons, triggers, sticks) as it changes. Each pad goes straight on to that
team's copy of the controller script (sim/pad/XInput.py). A phone that reopens the page gets its team back."""
import ast
import asyncio
import json
import socket
import threading
import time
from pathlib import Path

from aiohttp import WSMsgType, web

import config as C

PAGE = Path(__file__).resolve().parent / "pad" / "phone.html"
RELEASED = json.dumps({"buttons": []}).encode()
MAX_PAD_MESSAGE = 2048


def button_labels(script):
    """{button: what it does}, read from the controller script's settings (the script isn't run)."""
    tree = ast.parse(Path(script).read_text(encoding="utf-8"))
    names, macros, manual = {}, {}, []
    for node in tree.body:
        if not (isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name)):
            continue
        name, value = node.targets[0].id, node.value
        if name == "BUTTON_MACROS" and isinstance(value, ast.Dict):
            macros = {k.value: v.id for k, v in zip(value.keys, value.values)
                      if isinstance(k, ast.Constant) and isinstance(v, ast.Name)}
        elif isinstance(value, ast.Constant) and isinstance(value.value, str):
            names[name] = value.value
        elif name == "MANUAL_MODE_BUTTONS" and isinstance(value, ast.Tuple):
            manual = [v.value for v in value.elts if isinstance(v, ast.Constant)]
    labels = {button: macro.replace("_", " ").lower() for button, macro in macros.items()}
    for setting, does in (("ZERO_YAW_BUTTON", "zero yaw"), ("CLEAR_ERRORS_BUTTON", "clear errors"),
                          ("ARM_ESTOP_BUTTON", "arm stop"), ("ARM_ESTOP_CLEAR_BUTTON", "clear arm stop"),
                          ("DRIVE_MODE_BUTTON", "drive mode")):
        if setting in names:
            labels[names[setting]] = does
    for button in manual:
        labels[button] = " / ".join(filter(None, [labels.get(button), "both: manual"]))
    return labels


class Seat:
    """One team a phone can take."""

    def __init__(self, team):
        self.team = team
        self.pad_port = C.PAD_PORT_FIRST + C.TEAMS.index(team)
        self.session = None     # the phone that has it (it keeps this in the page's storage)
        self.ws = None          # its connection, while it is there
        self.gone_since = None  # when it lost its connection
        self.status = {}


class Phones:
    def __init__(self, teams, labels, port):
        self.seats = {team: Seat(team) for team in teams}
        self.labels = labels
        self.lock = threading.Lock()
        self.events = []        # ("took" / "left", team) for the host's loop
        self.sockets = set()
        self.pad_out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.loop = None
        started, self.problem = threading.Event(), None
        threading.Thread(target=self._run, args=(port, started), daemon=True).start()
        started.wait(10)
        if self.problem or self.loop is None:
            raise OSError(self.problem or "the phone page didn't start")

    # ---------------- the web server (its own thread) ----------------
    def _run(self, port, started):
        async def serve():
            app = web.Application()
            app.router.add_get("/", self._page)
            app.router.add_get("/ws", self._socket)
            runner = web.AppRunner(app, access_log=None)
            await runner.setup()
            try:
                await web.TCPSite(runner, "0.0.0.0", port).start()
            except OSError as e:
                self.problem = str(e)
                started.set()
                return
            self.loop = asyncio.get_running_loop()
            started.set()
            await asyncio.Event().wait()

        asyncio.run(serve())

    async def _page(self, request):
        return web.FileResponse(PAGE, headers={"Cache-Control": "no-store"})

    async def _socket(self, request):
        ws = web.WebSocketResponse(heartbeat=5.0, max_msg_size=MAX_PAD_MESSAGE)
        await ws.prepare(request)
        self.sockets.add(ws)
        seat = None
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    m = json.loads(msg.data)
                    kind = m["type"]
                except (ValueError, KeyError, TypeError):
                    continue
                if kind == "pad":
                    if seat is not None and seat.ws is ws:
                        self._forward(seat, m)
                elif kind == "ping":
                    await ws.send_json({"type": "pong", "t": m.get("t")})
                elif kind == "hello":
                    seat = self._back(ws, str(m.get("session"))[:64])
                    await ws.send_json(self._teams(seat))
                    if seat is not None:
                        await ws.send_json({"type": "status", **seat.status})
                elif kind == "take":
                    seat = self._take(ws, str(m.get("session"))[:64], m.get("team"))
                    await self._send_teams()
                    if seat is not None:
                        await ws.send_json({"type": "status", **seat.status})
                elif kind == "leave" and seat is not None and seat.ws is ws:
                    self._free(seat)
                    seat = None
                    await self._send_teams()
        finally:
            self.sockets.discard(ws)
            if seat is not None and seat.ws is ws:
                with self.lock:
                    seat.ws, seat.gone_since = None, time.monotonic()
                self.pad_out.sendto(RELEASED, ("127.0.0.1", seat.pad_port))
        return ws

    def _forward(self, seat, m):
        pad = {"buttons": m.get("buttons", []), **{k: m.get(k, 0) for k in ("lt", "rt", "lx", "ly", "rx", "ry")}}
        try:
            self.pad_out.sendto(json.dumps(pad).encode(), ("127.0.0.1", seat.pad_port))
        except (OSError, TypeError, ValueError):
            pass

    def _back(self, ws, session):
        """The seat this phone had, now on this connection (None if it had none)."""
        with self.lock:
            for seat in self.seats.values():
                if seat.session == session:
                    self._move(seat, ws)
                    return seat
        return None

    def _take(self, ws, session, team):
        with self.lock:
            for seat in self.seats.values():
                if seat.session == session and seat.team != team:   # one team per phone
                    self._free(seat, locked=True)
            seat = self.seats.get(team)
            if seat is None or seat.session not in (None, session):
                return None
            if seat.session is None:
                seat.session = session
                self.events.append(("took", team))
            self._move(seat, ws)
            return seat

    def _move(self, seat, ws):
        old = seat.ws
        seat.ws, seat.gone_since = ws, None
        if old is not None and old is not ws:
            asyncio.ensure_future(old.send_json({"type": "moved"}))

    def _free(self, seat, locked=False):
        if not locked:
            with self.lock:
                return self._free(seat, locked=True)
        if seat.session is not None:
            self.events.append(("left", seat.team))
        seat.session = seat.ws = seat.gone_since = None
        seat.status = {}
        self.pad_out.sendto(RELEASED, ("127.0.0.1", seat.pad_port))

    def _teams(self, mine=None):
        return {"type": "teams", "labels": self.labels, "yours": mine.team if mine else None,
                "teams": [{"team": t, "free": s.session is None} for t, s in self.seats.items()]}

    async def _send_teams(self):
        for ws in list(self.sockets):
            seat = next((s for s in self.seats.values() if s.ws is ws), None)
            try:
                await ws.send_json(self._teams(seat))
            except (ConnectionError, RuntimeError):
                pass

    # ---------------- for the host's loop ----------------
    def poll(self):
        """[("took" / "left", team)] since the last call. A phone gone for LAN_PLAYER_LOST_AFTER leaves its team."""
        now = time.monotonic()
        lost = [s for s in self.seats.values() if s.gone_since is not None and now - s.gone_since > C.LAN_PLAYER_LOST_AFTER]
        for seat in lost:
            self._free(seat)
        if lost:
            asyncio.run_coroutine_threadsafe(self._send_teams(), self.loop)
        with self.lock:
            events, self.events = self.events, []
        return events

    def here(self, team):
        """Is that team's phone connected right now?"""
        return self.seats[team].ws is not None

    def tell(self, team, **status):
        """Tell that team's phone how its robot is doing (sent when it changes)."""
        seat = self.seats[team]
        if status == seat.status:
            return
        seat.status = status
        ws = seat.ws
        if ws is not None:
            asyncio.run_coroutine_threadsafe(self._tell(ws, status), self.loop)

    async def _tell(self, ws, status):
        try:
            await ws.send_json({"type": "status", **status})
        except (ConnectionError, RuntimeError):
            pass
