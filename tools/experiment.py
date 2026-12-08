import argparse
import csv
import datetime
import math
import pathlib
import queue
import re
import statistics
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import logger
import sim

TOOLS = pathlib.Path(__file__).resolve().parent
CTRLS = ["STEP", "P", "PI"]

PROFILE_CMD = {
    "jump": lambda a: f"RIG JUMP {a.target:g}",
    "ramp": lambda a: f"RIG RAMP {a.ramp:g}",
    "sine": lambda a: f"RIG SINE {a.amp:g} {a.period:g}",
}


def profile_def(name, a):
    if name == "jump":
        return {"type": "jump", "start": 90.0, "end": a.target, "hold": 5.0}
    if name == "ramp":
        return {"type": "ramp", "start": 30.0, "end": 150.0, "speed": a.ramp}
    return {"type": "sine", "start": 90.0, "amp": a.amp, "period": a.period, "cycles": 3}


def run_duration(name, a):
    return sim.TestRig(profile_def(name, a)).duration


class Session(logger.Recorder):
    def __init__(self, out_dir):
        super().__init__(out_dir)
        self.q = queue.Queue()

    def handle(self, line):
        line = line.strip()
        if not line:
            return
        if line.startswith("#H "):
            self._start(line[3:].strip())
        elif line.startswith("#"):
            self.q.put(line)
        elif line[0].isdigit():
            self._row(line)


class SimStm32(logger.FakeStm32):
    def __init__(self, speed):
        self.speed = speed
        self.state_lock = threading.Lock()
        self.p = SimpleNamespace(width=15.0, noise=0.005, ema=0.5,
                                 servo_speed=500.0, servo_tau=0.05, servo_db=0.5)
        self.plant = sim.Plant(self.p)
        self.pan_servo = sim.Servo(90.0, self.p)
        self.lamp_servo = sim.Servo(90.0, self.p)
        self.motion = sim.Motion(90.0, 10.0, 170.0, 90.0)
        self.kind, self.kp, self.ki, self.step_deg, self.db = "P", 4.0, 0.1, 0.5, 0.02
        self.ctl = self.new_ctl()
        self.rig = None
        self.lamp = 90.0
        self.target = 90.0
        self.e = 0.0
        self.run_ms = 0
        self.last_phase = sim.RIG_IDLE
        super().__init__()
        self.mode = 3

    def new_ctl(self):
        return sim.Controller(self.kind, self.kp, self.ki, self.step_deg, self.db)

    def set_mode(self, m):
        if m != self.mode:
            self.mode = m
            self._send(f"#EV MODE {self.MODES[m]}")
        self.ctl = self.new_ctl()

    def _command(self, w):
        try:
            with self.state_lock:
                ok = self._exec(w)
        except (ValueError, IndexError):
            self._send(f"#ERR ARGS {w[0]}")
            return
        if ok is None:
            super()._command(w)
        elif ok:
            self._send(f"#OK {w[0]}")
        else:
            self._send(f"#ERR RANGE {w[0]}")

    def _exec(self, w):
        c = w[0]
        if c == "MODE" and len(w) == 2 and w[1] in self.MODES:
            self.set_mode(self.MODES.index(w[1]))
            return True
        if c == "GOTO":
            pan, tilt = float(w[1]), float(w[2])
            if not (0.0 <= pan <= 180.0 and 0.0 <= tilt <= 180.0):
                return False
            self.target = pan
            self.set_mode(3)
            return True
        if c == "CTRL":
            if w[1] not in sim.CTRL_CODES:
                return False
            self.kind = w[1]
            self.ctl = self.new_ctl()
            return True
        if c in ("KP", "KI", "STEP", "DB", "VMAX"):
            v = float(w[1])
            lim = {"KP": (0.0, 20.0), "KI": (0.0, 5.0), "STEP": (1e-6, 10.0),
                   "DB": (0.0, 0.999), "VMAX": (1.0, 500.0)}[c]
            if not lim[0] <= v <= lim[1]:
                return False
            if c == "KP":
                self.kp = self.ctl.kp = v
            elif c == "KI":
                self.ki = self.ctl.ki = v
            elif c == "STEP":
                self.step_deg = self.ctl.step_deg = v
            elif c == "DB":
                self.db = self.ctl.db = v
            else:
                self.motion.dmax = v * sim.T
            return True
        if c == "SIGN":
            return w[1] in ("PAN", "TILT") and w[2] in ("1", "-1")
        if c == "RIG":
            return self._rig(w)
        return None

    def _rig(self, w):
        sub = w[1]
        if sub == "STOP":
            self.rig = None
            return True
        if sub == "JUMP":
            t = float(w[2])
            if not 20.0 <= t <= 160.0:
                return False
            prof = {"type": "jump", "start": 90.0, "end": t, "hold": 5.0}
        elif sub == "RAMP":
            v = float(w[2])
            if not 1.0 <= v <= 90.0:
                return False
            prof = {"type": "ramp", "start": 30.0, "end": 150.0, "speed": v}
        elif sub == "SINE":
            amp, per = float(w[2]), float(w[3])
            if amp <= 0.0 or not 20.0 <= 90.0 - amp or 90.0 + amp > 160.0 or not 2.0 <= per <= 60.0:
                return False
            prof = {"type": "sine", "start": 90.0, "amp": amp, "period": per, "cycles": 3}
        else:
            return False
        rig = sim.TestRig(prof)
        rig.angle = self.lamp
        self.rig = rig
        return True

    def _tick(self):
        while self.running:
            time.sleep(sim.T / self.speed)
            with self.state_lock:
                row = self._step()
            if self.log_on:
                self._send(",".join(str(v) for v in row))

    def _step(self):
        self.t_ms += 20
        acc = 0.0
        lamp_pos = pan_pos = 0.0
        for _ in range(sim.SUB):
            lamp_pos = self.lamp_servo.step(self.lamp)
            pan_pos = self.pan_servo.step(self.motion.pos)
            acc += self.plant.sensor(lamp_pos, pan_pos)
        self.e = self.p.ema * (acc / sim.SUB) + (1.0 - self.p.ema) * self.e

        if self.mode in (0, 1):
            k = -1.0 if self.mode == 1 else 1.0
            self.motion.move(self.ctl.update(k * self.e, self.motion.sat))
        elif self.mode == 3:
            self.motion.move(self.target - self.motion.pos)

        phase = sim.RIG_IDLE
        if self.rig is not None:
            self.rig.step()
            self.lamp = self.rig.angle
            phase = self.rig.phase

        p_uw = 700000.0 * max(0.0, math.cos(math.radians(lamp_pos - pan_pos)))
        if phase == sim.RIG_RUN:
            if self.last_phase != sim.RIG_RUN:
                self.e_mj = 0.0
                self.run_ms = self.t_ms
            self.e_mj += p_uw * 0.02 / 1000.0
        if phase == sim.RIG_DONE and self.last_phase == sim.RIG_RUN:
            self._send(f"#EV RIG DONE e_mj={round(self.e_mj)} t_ms={self.t_ms - self.run_ms}")
        self.last_phase = phase

        left = 2.0 * (1.0 + self.e) / 2.0
        right = 2.0 * (1.0 - self.e) / 2.0
        lv, rv = round(left / 2.0 * 1000), round(right / 2.0 * 1000)
        return [self.t_ms, lv, rv, lv, rv, 2000, round(self.e * 1000), 0,
                round(self.motion.pos * 10), 900, self.mode, sim.CTRL_CODES[self.kind],
                round(self.lamp * 10), 5100, round(p_uw / 5.1), round(p_uw),
                round(self.e_mj), phase, 0]


class Device:
    def __init__(self, port, rec, speed):
        self.port = port
        self.rec = rec
        self.speed = speed
        self.stop = threading.Event()
        self.th = threading.Thread(target=logger.reader, args=(port, rec, self.stop), daemon=True)
        self.th.start()

    def drain(self):
        while True:
            try:
                self.rec.q.get_nowait()
            except queue.Empty:
                return

    def next_line(self, end, what):
        left = end - time.monotonic()
        if left <= 0 or self.stop.is_set():
            raise RuntimeError(f"{what}: bez odpovede")
        try:
            return self.rec.q.get(timeout=left)
        except queue.Empty:
            raise RuntimeError(f"{what}: bez odpovede")

    def cmd(self, text, timeout=2.0):
        self.drain()
        self.port.write((text + "\n").encode("ascii"))
        end = time.monotonic() + timeout
        while True:
            line = self.next_line(end, text)
            if line.startswith("#OK"):
                return
            if line.startswith("#ERR"):
                raise RuntimeError(f"{text}: {line}")

    def wait_event(self, prefix, timeout):
        end = time.monotonic() + timeout
        while True:
            line = self.next_line(end, prefix)
            if line.startswith(prefix):
                return line

    def sleep(self, s):
        time.sleep(s / self.speed)

    def close(self):
        self.stop.set()
        self.th.join(timeout=1.0)
        self.port.close()
        self.rec.close()


def run_one(dev, a, job):
    kind, profile, mode, ctrl, rep = job
    name = f"E_{profile}_{mode}_{rep}" if kind == "energy" else f"{profile}_{ctrl}_{rep}"
    dev.cmd("LOG OFF")
    dev.cmd("RIG STOP")
    if mode == "FIXED":
        dev.cmd(f"GOTO {a.fixed[0]:g} {a.fixed[1]:g}")
    else:
        dev.cmd(f"CTRL {ctrl}")
        dev.cmd(f"KP {a.kp:g}")
        dev.cmd(f"KI {a.ki:g}")
        dev.cmd(f"STEP {a.step:g}")
        dev.cmd(f"MODE {mode}")
    dev.rec.name = name
    dev.cmd("LOG ON")
    dev.cmd(PROFILE_CMD[profile](a))
    limit = 140.0 / 20.0 + 2.0 + run_duration(profile, a) + 10.0
    line = dev.wait_event("#EV RIG DONE", limit / a.speed + 5.0)
    m = re.search(r"e_mj=(-?\d+)\s+t_ms=(\d+)", line)
    dev.sleep(a.tail)
    dev.cmd("LOG OFF")
    path = dev.rec.path
    dev.rec.close()
    return {"file": path.name if path else "", "kind": kind, "profile": profile, "mode": mode,
            "ctrl": ctrl, "rep": rep,
            "e_mj": int(m.group(1)) if m else "", "t_ms": int(m.group(2)) if m else ""}


def build_plan(a):
    plan = []
    if not a.energy_only:
        for profile in a.profiles:
            for rep in range(1, a.reps + 1):
                for ctrl in a.ctrl:
                    plan.append(("track", profile, "TRACK", ctrl, rep))
    if a.energy or a.energy_only:
        for profile in a.energy_profiles:
            for rep in range(1, a.reps + 1):
                for mode in ("TRACK", "FIXED"):
                    plan.append(("energy", profile, mode, a.energy_ctrl, rep))
    return plan


def energy_summary(results):
    groups = {}
    for r in results:
        if r["kind"] != "energy" or r["e_mj"] == "":
            continue
        key = r["profile"]
        groups.setdefault(key, {}).setdefault(r["mode"], []).append(r["e_mj"] / 1000.0)
    lines = []
    for profile, g in groups.items():
        if "FIXED" not in g or "TRACK" not in g:
            continue
        tr, fx = g["TRACK"], g["FIXED"]
        mt, mf = statistics.mean(tr), statistics.mean(fx)
        st = statistics.stdev(tr) if len(tr) > 1 else 0.0
        sf = statistics.stdev(fx) if len(fx) > 1 else 0.0
        gain = 100.0 * (mt - mf) / mf if mf > 0 else math.nan
        lines.append(f"{profile:<6} TRACK {mt:7.2f}±{st:.2f} J   FIXED {mf:7.2f}±{sf:.2f} J   zisk {gain:+.1f} %")
    return lines


def write_results(path, results):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["file", "kind", "profile", "mode", "ctrl", "rep", "e_mj", "t_ms"])
        w.writeheader()
        w.writerows(results)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=logger.DEFAULT_BAUD)
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--speed", type=float, default=10.0)
    ap.add_argument("--profiles", nargs="+", default=["jump", "ramp", "sine"], choices=list(PROFILE_CMD))
    ap.add_argument("--ctrl", nargs="+", default=CTRLS, choices=CTRLS)
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--kp", type=float, default=4.0)
    ap.add_argument("--ki", type=float, default=0.1)
    ap.add_argument("--step", type=float, default=0.5)
    ap.add_argument("--target", type=float, default=110.0)
    ap.add_argument("--ramp", type=float, default=15.0)
    ap.add_argument("--amp", type=float, default=30.0)
    ap.add_argument("--period", type=float, default=10.0)
    ap.add_argument("--energy", action="store_true")
    ap.add_argument("--energy-only", action="store_true")
    ap.add_argument("--energy-profiles", nargs="+", default=["ramp", "sine"], choices=list(PROFILE_CMD))
    ap.add_argument("--energy-ctrl", default="PI", choices=CTRLS)
    ap.add_argument("--fixed", nargs=2, type=float, default=[90.0, 90.0], metavar=("PAN", "TILT"))
    ap.add_argument("--tail", type=float, default=1.0)
    ap.add_argument("--width", type=float, default=15.0)
    ap.add_argument("--out")
    ap.add_argument("--no-analyze", action="store_true")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()

    if not a.fake and not a.port:
        ap.error("zadaj --port COMx alebo --fake")
    if not a.fake:
        a.speed = 1.0

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out = pathlib.Path(a.out) if a.out else TOOLS / "data" / f"exp_{stamp}"
    out.mkdir(parents=True, exist_ok=True)

    plan = build_plan(a)
    est = sum(4.0 + 2.0 + run_duration(p, a) + a.tail + 1.0 for _, p, _, _, _ in plan) / a.speed
    print(f"{len(plan)} behov, odhad {est / 60.0:.1f} min, výstup {out}")

    port = SimStm32(a.speed) if a.fake else logger.open_port(a.port, a.baud)
    dev = Device(port, Session(out), a.speed)
    results = []
    try:
        dev.cmd("PING")
        for i, job in enumerate(plan, 1):
            print(f"[{i}/{len(plan)}] {' '.join(str(x) for x in job)}")
            r = run_one(dev, a, job)
            results.append(r)
            write_results(out / "behy.csv", results)
    except KeyboardInterrupt:
        print("prerušené")
    except RuntimeError as ex:
        print(f"chyba: {ex}")
        for c in ("RIG STOP", "LOG OFF"):
            try:
                dev.cmd(c)
            except RuntimeError:
                pass
    finally:
        dev.close()

    if not results:
        return
    write_results(out / "behy.csv", results)
    print(f"\nzoznam behov: {out / 'behy.csv'}")

    lines = energy_summary(results)
    if lines:
        print("\nenergia počas RUN:")
        for ln in lines:
            print(ln)

    if a.no_analyze:
        return
    track = [str(out / r["file"]) for r in results if r["kind"] == "track" and r["file"]]
    if not track:
        return
    cmd = [sys.executable, str(TOOLS / "analyze.py"), *track,
           "--width", f"{a.width:g}", "--out", str(out / "analyza")]
    if a.no_plot:
        cmd.append("--no-plot")
    subprocess.run(cmd)


if __name__ == "__main__":
    main()