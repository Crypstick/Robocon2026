"""Match flow and scoring (rulebook 4-3, 4-5). Referee judgement calls, the identification cone and the weight
tie-break are not simulated."""
import csv
import datetime
from pathlib import Path

import config as C
import world

HALF = C.FIELD / 2
PHASES = ("settle", "countdown", "running", "ended")


class Game:
    def __init__(self, sim):
        self.sim = sim
        self.reset()

    def reset(self):
        self.phase = "settle"
        self.phase_start = self.sim.time
        self.run_start = None
        self.false_start = False
        self.dumped = False
        self.final = None
        self.score = self._empty()

    @staticmethod
    def _empty():
        return dict(total=0, points=0, sets=0, correct={c: 0 for c in C.CATEGORIES}, wrong=0, unseparated=0,
                    others=0)

    # where an item is: ("field",), ("bin", Bin), ("out",)
    def where(self, it):
        x, y, z = self.sim.d.xpos[it.bid]
        for b in self.sim.bins:
            if b.contains(x, y, 0.005) and -0.02 < z < C.BIN_H + 0.12:
                return ("bin", b)
        if abs(x) > HALF or abs(y) > HALF or z < -0.05:
            return ("out",)
        return ("field",)

    def time_left(self):
        if self.phase == "running":
            return max(0.0, C.MATCH_TIME - (self.sim.time - self.run_start))
        if self.phase == "ended" and self.final:
            return self.final["time_left"]
        return C.MATCH_TIME

    def countdown_text(self):
        if self.phase == "settle":
            return "get ready"
        if self.phase == "countdown":
            left = C.COUNTDOWN - (self.sim.time - self.phase_start)
            return str(int(left) + 1)
        if self.phase == "running" and self.sim.time - self.run_start < 1.0:
            return "GO!"
        return ""

    def _compute(self):
        s = self._empty()
        for it in self.sim.items:
            if it.state != "free":
                continue
            w = self.where(it)
            if w[0] == "out":
                if self.phase == "running" and not self.dumped:
                    self.dumped = True
                    self.sim.say(f"ILLEGAL DUMPING: {it.label} left the field (-{C.DUMPING_PENALTY}, once per match)")
                continue
            if w[0] != "bin":
                continue
            b = w[1]
            if it.capped or it.lidded:
                s["unseparated"] += 1
                s["points"] -= C.UNSEPARATED_PENALTY
            elif b.category == it.category:
                if b.team == C.MY_TEAM:
                    s["correct"][it.category] += 1
                    s["points"] += C.CORRECT_POINTS
                else:
                    s["others"] += 1      # scores for that bin's team, not us
            else:
                s["wrong"] += 1
                s["points"] -= C.BATTERY_WRONG_PENALTY if it.category == "battery" else C.WRONG_PENALTY
        s["sets"] = min(s["correct"].values())
        s["total"] = s["points"] * (s["sets"] + 1) - (C.FALSE_START_PENALTY if self.false_start else 0) \
            - (C.DUMPING_PENALTY if self.dumped else 0)
        return s

    def _all_sorted(self):
        for it in self.sim.items:
            if it.state in ("held", "basket", "uncapper"):
                return False
            if it.state == "free" and self.where(it)[0] == "field":
                return False
        return True

    def update(self, now, slave):
        t = now - self.phase_start
        if self.phase in ("settle", "countdown"):
            moving = slave.trans_vel != 0 or slave.cmd_rot != 0 or slave.pending is not None
            if moving and self.phase == "countdown" and not self.false_start:
                self.false_start = True
                self.sim.say(f"FALSE START (-{C.FALSE_START_PENALTY})")
        if self.phase == "settle" and t >= C.SETTLE_TIME:
            self.phase, self.phase_start = "countdown", now
        elif self.phase == "countdown" and t >= C.COUNTDOWN:
            self.phase, self.phase_start, self.run_start = "running", now, now
            self.sim.say("whistle! GO")
        if self.phase in ("running", "countdown", "settle"):
            self.score = self._compute()
        if self.phase == "running":
            elapsed = now - self.run_start
            if elapsed >= C.MATCH_TIME or self._all_sorted():
                self._end(elapsed)

    def _end(self, elapsed):
        self.phase = "ended"
        s = self.score
        self.final = dict(s, time_left=max(0.0, C.MATCH_TIME - elapsed), elapsed=elapsed)
        self.sim.say(f"MATCH OVER: {s['total']} points, {s['sets']} set(s), time used {elapsed:.1f} s")
        path = Path(__file__).with_name(C.RESULTS_CSV)
        new = not path.exists()
        with path.open("a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["finished", "match_time", "time_used", "total", "item_points", "sets", "combustible",
                            "plastic", "battery", "recyclable", "wrong", "unseparated", "false_start", "dumping"])
            w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), C.MATCH_TIME, f"{elapsed:.1f}",
                        s["total"], s["points"], s["sets"], *[s["correct"][c] for c in C.CATEGORIES], s["wrong"],
                        s["unseparated"], int(self.false_start), int(self.dumped)])
