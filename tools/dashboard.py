"""Loopback-only monitor for the Webots circuit."""

import csv
import io
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
os.chdir(ROOT)
COURSE = json.loads(Path("worlds/circuit.path.json").read_text())
LENGTH = COURSE["course_length_m"]
STORE = ROOT / "logs/dashboard"
URL = "http://127.0.0.1:8080"
LANGS = ("python", "cpp")


def metrics(samples):
    if samples[-1]["t"] - samples[0]["t"] < 2.95:
        return None

    def mean(key):
        values = [r[key] for r in samples if r.get(key) is not None]
        return sum(values) / len(values) if values else None

    rms = math.sqrt(sum(r["lat_err_true_m"] ** 2 for r in samples) / len(samples))
    return [mean("v_true"), rms * 1000, mean("cpu_percent")]


class Run:
    def __init__(self, folder, lang, scored):
        self.folder = folder / lang
        self.folder.mkdir()
        self.speed = self.folder / "speed"
        self.data = {"status": "Starting", "laps": [], "history": []}
        self.updated = time.monotonic()
        self.stream = None
        self.error_sum = 0
        self.count = 0
        self.previous = 0
        self.recent = deque()
        self.scored = scored
        env = dict(
            os.environ,
            LAB_TRACK="circuit",
            LAB_SPEED=str(self.speed),
            LAB_STOP=str(self.folder / "stop"),
            LAB_SCORED="1" if scored else "",
            PATH_LOG_ROOT=str(self.folder),
            PATH_LATEST_TXT=str(self.folder / "latest.txt"),
            LOG_FLUSH_EVERY="4",
            LINE_FOLLOWER_ARGS="--detector classical --tag " + lang,
        )
        if not scored:
            del env["LAB_SCORED"]
        with (self.folder / "console.txt").open("w") as console:
            self.proc = subprocess.Popen(
                ["tools/car-lab", lang],
                env=env,
                stdout=console,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )

    def finish(self, status):
        self.data["status"] = status
        if self.stream:
            self.stream.close()
        try:
            if self.stream and self.proc.poll() is None:
                (self.folder / "stop").touch()
                try:
                    self.proc.wait(timeout=6)
                    return
                except subprocess.TimeoutExpired:
                    pass
            os.killpg(self.proc.pid, signal.SIGTERM)
            self.proc.wait(timeout=1)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait()
        except ProcessLookupError:
            pass

    def compare(self, row):
        """Compare consecutive stable settings using simulation time."""
        now = row["t"]
        while self.recent and self.recent[0]["t"] < now - 3:
            self.recent.popleft()
        keys = ("cap", "lookahead_limit")
        if self.recent and any(row[k] != self.recent[-1][k] for k in keys):
            self.data["change"] = {
                "t": now,
                "before": metrics(self.recent),
                "old": [self.recent[-1][k] for k in keys],
                "new": [row[k] for k in keys],
            }
            self.recent.clear()
        self.recent.append(row)
        change = self.data.get("change")
        if change and "after" not in change and now - change["t"] >= 3:
            change["after"] = metrics(self.recent)

    def frame(self, row):
        d = self.data
        t = row["t"]
        progress = row["progress_m"]
        err = row["lat_err_true_m"]
        if not self.scored:
            self.compare(row)
        self.error_sum += err**2
        self.count += 1
        d.update(
            status="Running", row=row, rms=1000 * math.sqrt(self.error_sum / self.count)
        )
        if self.count % 8 == 1:
            d["history"].append(
                [
                    row.get(k)
                    for k in ("t", "cpu_percent", "rss_mb", "v_true", "lat_err_true_m")
                ]
            )
            d["history"] = d["history"][-240:]
        if not self.scored and abs(err) > COURSE["road_width_m"] / 2:
            d["status"] = "Off road"
        if self.scored:
            if (
                abs(err) > COURSE["road_width_m"] / 2
                or abs(progress - self.previous) > 0.2
            ):
                return "Off course"
            if t > 12 * LENGTH / row["cap"]:
                return "Timed out"
        self.previous = progress
        if row["laps"] > len(d["laps"]):
            d["laps"].append(round(t - sum(d["laps"]), 3))
            if len(d["laps"]) == 3:
                d["cpu_per_m"] = row["cpu_s"] / (3 * LENGTH)
                return "Finished"

    def update(self):
        now = time.monotonic()
        if not self.stream:
            path = next(self.folder.glob("*/frames.jsonl"), None)
            if path:
                self.stream = path.open("rb")
        if self.stream:
            while True:
                offset = self.stream.tell()
                line = self.stream.readline()
                if not line.endswith(b"\n"):
                    self.stream.seek(offset)
                    break
                self.updated = now
                result = self.frame(json.loads(line))
                if result:
                    return result
        if self.proc.poll() is not None:
            return "Exited"
        if now - self.updated > 120:
            return "No telemetry"
        if now - self.updated > 4 and self.stream:
            self.data["status"] = "Paused or stale"


def score(results):
    if any(results[k]["status"] != "Finished" for k in LANGS):
        return
    for d in results.values():
        d["time"] = sum(d["laps"])
        d["score"] = 0
    for key, weight, floor in [
        ("time", 40, 0.001),
        ("cpu_per_m", 35, 0.001),
        ("rms", 25, 1),
    ]:
        best = max(floor, min(d[key] for d in results.values()))
        for d in results.values():
            d["score"] += weight * best / max(d[key], floor)


class Session:
    def __init__(self):
        self.active = {}
        self.state = {"mode": "Idle", "runs": {}, "id": ""}
        self.queue = []

    def start(self, mode):
        if self.active:
            raise ValueError("Already running")
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        self.folder = STORE / stamp
        self.folder.mkdir(parents=True)
        self.state = {"mode": mode, "id": stamp, "runs": {}}
        self.queue = list(LANGS)
        self.launch()

    def launch(self):
        while self.queue:
            lang = self.queue.pop(0)
            scored = self.state["mode"] == "benchmark"
            run = self.active[lang] = Run(self.folder, lang, scored)
            self.state["runs"][lang] = run.data
            if scored:
                break

    def update(self, stop=False):
        if not self.active:
            return
        if stop:
            self.queue.clear()
        for lang, run in list(self.active.items()):
            result = "Stopped" if stop else run.update()
            if result:
                run.finish(result)
                del self.active[lang]
        if not self.active and self.queue:
            self.launch()
        if not self.active:
            if self.state["mode"] == "benchmark" and not stop:
                score(self.state["runs"])
            (self.folder / "result.json").write_text(json.dumps(self.state))

    def tune(self, target, cap=None, lookahead=None):
        runs = [r for lang, r in self.active.items() if target in ("both", lang)]
        if self.state["mode"] != "race" or not runs:
            raise ValueError("Select an active practice robot")
        if cap is None and lookahead is None:
            raise ValueError("Missing setting")
        if cap is not None and not 0.14 <= cap <= 0.90:
            raise ValueError("Speed outside range")
        if lookahead is not None and not 0.20 <= lookahead <= 0.72:
            raise ValueError("Look-ahead outside range")
        for run in runs:
            for name, value in (("speed", cap), ("lookahead", lookahead)):
                if value is not None:
                    temp = run.folder / (name + ".tmp")
                    temp.write_text(str(float(value)))
                    temp.replace(run.folder / name)


session = Session()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, body, mime="application/json"):
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            return self.reply(Path("tools/dashboard.html").read_bytes(), "text/html")
        if self.path == "/course":
            return self.reply(json.dumps(COURSE).encode())
        if self.path == "/state":
            return self.reply(
                json.dumps(dict(session.state, active=list(session.active))).encode()
            )
        if self.path == "/history":
            return self.reply(
                json.dumps(
                    [
                        p.parent.name
                        for p in sorted(STORE.glob("*/result.json"), reverse=True)
                    ]
                ).encode()
            )
        if self.path.startswith("/csv/"):
            name = self.path[5:]
            if name.replace("-", "").isdigit() and (STORE / name).is_dir():
                output = io.StringIO()
                writer = csv.writer(output)
                keys = (
                    "step",
                    "t",
                    "laps",
                    "progress_m",
                    "x",
                    "z",
                    "cap",
                    "lookahead_limit",
                    "lookahead_m",
                    "v_true",
                    "lat_err_true_m",
                    "conf",
                    "cpu_percent",
                    "cpu_s",
                    "rss_mb",
                    "vision_ms",
                    "frame_ms",
                )
                writer.writerow(("controller", *keys))
                for lang in LANGS:
                    for path in (STORE / name / lang).glob("*/frames.jsonl"):
                        with path.open() as stream:
                            for line in stream:
                                if line.endswith("\n"):
                                    row = json.loads(line)
                                    writer.writerow((lang, *(row.get(k) for k in keys)))
                return self.reply(output.getvalue().encode(), "text/csv")
        if self.path.startswith("/history/"):
            name = self.path[9:]
            if name.replace("-", "").isdigit():
                path = STORE / name / "result.json"
                if path.is_file():
                    return self.reply(path.read_bytes())
        self.send_error(404)

    def do_POST(self):
        if (
            self.headers.get("Origin") not in (URL, "http://localhost:8080")
            or self.headers.get("X-Lab") != "1"
        ):
            return self.send_error(403)
        try:
            if self.path in ("/race", "/benchmark"):
                session.start(self.path[1:])
            elif self.path == "/stop":
                session.update(True)
            elif self.path == "/speed":
                data = json.loads(
                    self.rfile.read(min(256, int(self.headers["Content-Length"])))
                )
                session.tune(data["target"], data.get("cap"), data.get("lookahead"))
            else:
                return self.send_error(404)
        except (ValueError, KeyError, TypeError) as error:
            return self.send_error(400, str(error))
        self.reply(b"{}")


def open_browser():
    if not os.getenv("LAB_NO_BROWSER"):
        subprocess.Popen(["xdg-open", URL], start_new_session=True)


def main(mode):
    try:
        server = HTTPServer(("127.0.0.1", 8080), Handler)
    except OSError:
        # A second launcher invocation should reuse our existing session.
        with urlopen(URL + "/course", timeout=2) as response:
            if json.load(response) != COURSE:
                raise
        if mode != "dashboard":
            request = Request(
                URL + "/" + mode, data=b"", headers={"Origin": URL, "X-Lab": "1"}
            )
            with urlopen(request, timeout=5):
                pass
        open_browser()
        return
    with server:
        server.timeout = 0.1
        signal.signal(signal.SIGTERM, signal.default_int_handler)
        print(URL, flush=True)
        try:
            if mode != "dashboard":
                session.start(mode)
            open_browser()
            while True:
                server.handle_request()
                session.update()
        except KeyboardInterrupt:
            pass
        finally:
            session.update(True)


if __name__ == "__main__":
    main(sys.argv[1])
