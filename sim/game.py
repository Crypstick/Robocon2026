"""Match flow and scoring (rulebook 4-3, 4-5). Referee judgement calls, the identification cone and the weight
tie-break are not simulated."""
import csv
import datetime
from pathlib import Path

import config as C
import world

HALF = C.FIELD / 2
PHASES = ("lobby", "settle", "countdown", "running", "ended")   # lobby: sim/host.py only, until the host starts


class Game:
    def __init__(self, sim):
        self.sim = sim
        self.reset()

    def reset(self, lobby=False):
        self.phase = "lobby" if lobby else "settle"
        self.phase_start = self.sim.time
        self.run_start = None
        self.teams = [r.team for r in self.sim.active]      # who plays this match
        self.false_start = set()     # teams
        self.dumped = set()
        self.final = None            # {team: score} once it is over
        self.time_used = None
        self.scores = {team: self._empty() for team in self.teams}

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
            return max(0.0, C.MATCH_TIME - self.time_used)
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

    def _placer(self, it):
        """The team an item's penalties go to: whoever gripped it last (nobody, if robots only pushed it)."""
        if len(self.sim.robots) == 1:
            return self.sim.robots[0].team
        return it.last_team if it.last_team in self.teams else None

    def _compute(self):
        scores = {team: self._empty() for team in self.teams}
        nobody = self._empty()
        for it in self.sim.items:
            if it.state != "free":
                continue
            w = self.where(it)
            if w[0] == "field":
                continue
            placer = self._placer(it)
            if w[0] == "out":
                if self.phase == "running" and placer and placer not in self.dumped:
                    self.dumped.add(placer)
                    self.sim.say(f"ILLEGAL DUMPING: {it.label} left the field (-{C.DUMPING_PENALTY}, once per match)", placer)
                continue
            b = w[1]
            s = scores.get(placer, nobody)
            if it.capped or it.lidded:
                s["unseparated"] += 1
                s["points"] -= C.UNSEPARATED_PENALTY
            elif b.category == it.category:
                if b.team in scores:          # scores for that bin's team, whoever put it there
                    scores[b.team]["correct"][it.category] += 1
                    scores[b.team]["points"] += C.CORRECT_POINTS
                if b.team != placer:
                    s["others"] += 1
            else:
                s["wrong"] += 1
                s["points"] -= C.BATTERY_WRONG_PENALTY if it.category == "battery" else C.WRONG_PENALTY
        for team, s in scores.items():
            s["sets"] = min(s["correct"].values())
            s["total"] = s["points"] * (s["sets"] + 1) - (C.FALSE_START_PENALTY if team in self.false_start else 0) \
                - (C.DUMPING_PENALTY if team in self.dumped else 0)
        return scores

    def _all_sorted(self):
        for it in self.sim.items:
            if it.state in ("held", "basket", "uncapper"):
                return False
            if it.state == "free" and self.where(it)[0] == "field":
                return False
        return True

    def update(self, now):
        if self.phase == "lobby":
            return
        t = now - self.phase_start
        if self.phase == "countdown":
            for r in self.sim.active:
                sl = r.slave
                moving = sl.trans_vel != 0 or sl.cmd_rot != 0 or sl.pending is not None
                if moving and r.team in self.scores and r.team not in self.false_start:
                    self.false_start.add(r.team)
                    self.sim.say(f"FALSE START (-{C.FALSE_START_PENALTY})", r.team)
        if self.phase == "settle" and t >= C.SETTLE_TIME:
            self.phase, self.phase_start = "countdown", now
        elif self.phase == "countdown" and t >= C.COUNTDOWN:
            self.phase, self.phase_start, self.run_start = "running", now, now
            self.sim.say("whistle! GO")
        if self.phase in ("running", "countdown", "settle"):
            self.scores = self._compute()
        if self.phase == "running":
            elapsed = now - self.run_start
            if elapsed >= C.MATCH_TIME or self._all_sorted():
                self._end(elapsed)

    def _end(self, elapsed):
        self.phase = "ended"
        self.final, self.time_used = self.scores, elapsed
        for team, s in self.scores.items():
            self.sim.say(f"MATCH OVER: {s['total']} points, {s['sets']} set(s), time used {elapsed:.1f} s", team)
        if len(self.sim.robots) == 1:
            self._save(C.RESULTS_CSV, elapsed, self.teams)
            return
        ranking = sorted(self.scores, key=lambda team: -self.scores[team]["total"])
        self.sim.say("result: " + ", ".join(f"{team} {self.scores[team]['total']}" for team in ranking))
        self._save(C.LAN_RESULTS_CSV, elapsed, ranking, team_column=True)

    def _save(self, name, elapsed, teams, team_column=False):
        path = Path(__file__).with_name(name)
        new = not path.exists()
        finished = datetime.datetime.now().isoformat(timespec="seconds")
        with path.open("a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["finished", *(["team"] if team_column else []), "match_time", "time_used", "total", "item_points",
                            "sets", "combustible", "plastic", "battery", "recyclable", "wrong", "unseparated", "false_start",
                            "dumping"])
            for team in teams:
                s = self.scores[team]
                w.writerow([finished, *([team] if team_column else []), C.MATCH_TIME, f"{elapsed:.1f}",
                            s["total"], s["points"], s["sets"], *[s["correct"][c] for c in C.CATEGORIES], s["wrong"],
                            s["unseparated"], int(team in self.false_start), int(team in self.dumped)])
