#!/usr/bin/env python3
"""Health watchdog for the NUC docker micro-ROS agent.

Detects two failure modes seen on the fleet:

1. A 1 Hz "session re-established" storm from one or more XRCE clients.
2. micro-ROS nodes still advertised in the ROS graph whose configured IP is
   unreachable and/or has had no recent XRCE session activity (Fast DDS
   participant leak after CLIENT_DEAD_TIME has already reaped the XRCE
   session).

On a confirmed fault it restarts the microros-agent container with a
cooldown and logs the reason. It never writes /fleet/allow_drive, never
sends telnet or motion commands, and never auto-pulls a newer agent image
(it only logs if Docker Hub reports a newer jazzy digest).

Config: JSON (see config/microros_agent_watchdog.json). Stdlib only.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from collections import defaultdict, deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Deque, Dict, Iterable, List, Optional, Tuple

SESSION_RE = re.compile(
    r"session (?P<kind>re-established|established|closed)"
    r".*?address:\s*(?P<ip>\d+\.\d+\.\d+\.\d+):(?P<port>\d+)",
    re.IGNORECASE | re.DOTALL,
)
DOCKER_TS_RE = re.compile(
    r"^(?P<ts>\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d+)?(?:Z|[+-]\d{2}:\d{2}))"
)
BRACKET_TS_RE = re.compile(r"\[(\d+\.\d+)\]")
DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "config" / "microros_agent_watchdog.json"


def utcnow() -> datetime:
    return datetime.now(timezone.utc)


def iso(ts: Optional[datetime] = None) -> str:
    return (ts or utcnow()).strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def parse_iso(value: str) -> Optional[datetime]:
    raw = value.strip()
    if raw.endswith("Z"):
        raw = raw[:-1] + "+00:00"
    if "." in raw:
        head, rest = raw.split(".", 1)
        frac, tz = rest, ""
        for sep in ("+", "-"):
            # timezone on the fractional part only when rest starts with digits
            pass
        m = re.match(r"^(\d+)(.*)$", rest)
        if m:
            frac = m.group(1)[:6].ljust(6, "0")
            tzpart = m.group(2) or "+00:00"
            raw = f"{head}.{frac}{tzpart}"
    try:
        return datetime.fromisoformat(raw)
    except ValueError:
        return None


def load_config(path: Path) -> dict:
    cfg = {
        "container": "microros-agent",
        "brain_container": "fleet-brain",
        "image": "microros/micro-ros-agent:jazzy",
        "poll_interval_s": 15,
        "log_lookback_s": 3600,
        "storm_window_s": 15,
        "storm_min_reestablishes": 8,
        "storm_confirm_s": 45,
        "stale_xrce_s": 120,
        "stale_confirm_s": 600,
        "stale_spare_healthy": True,
        "ping_timeout_s": 1,
        "restart_cooldown_s": 900,
        "hub_check_interval_s": 21600,
        "disable_file": "/data/swarm/run/microros-agent-watchdog.disable",
        "log_file": "/data/swarm/logs/microros-agent-watchdog.log",
        "clients": [],
    }
    if path.is_file():
        with path.open() as fh:
            incoming = json.load(fh)
        cfg.update(incoming)
    return cfg


class Logger:
    def __init__(self, path: str) -> None:
        self.path = Path(path) if path else None
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)

    def log(self, level: str, msg: str) -> None:
        line = f"{iso()} {level} {msg}"
        print(line, flush=True)
        if not self.path:
            return
        try:
            with self.path.open("a") as fh:
                fh.write(line + "\n")
        except OSError as exc:
            print(f"{iso()} WARN log write failed: {exc}", flush=True)


def run(cmd: List[str], timeout: int = 30) -> Tuple[int, str, str]:
    try:
        proc = subprocess.run(
            cmd,
            check=False,
            capture_output=True,
            text=True,
            timeout=timeout,
        )
        return proc.returncode, proc.stdout, proc.stderr
    except subprocess.TimeoutExpired as exc:
        out = exc.stdout or ""
        err = exc.stderr or f"timeout after {timeout}s"
        if isinstance(out, bytes):
            out = out.decode("utf-8", "replace")
        if isinstance(err, bytes):
            err = err.decode("utf-8", "replace")
        return 124, out, err
    except OSError as exc:
        return 127, "", str(exc)


def ping_ok(ip: str, timeout_s: int) -> bool:
    rc, _, _ = run(["ping", "-c", "1", "-W", str(max(1, int(timeout_s))), ip], timeout=timeout_s + 2)
    return rc == 0


def tcp_open(ip: str, port: int, timeout_s: float = 1.5) -> bool:
    sock = socket.socket()
    sock.settimeout(timeout_s)
    try:
        return sock.connect_ex((ip, port)) == 0
    except OSError:
        return False
    finally:
        sock.close()


def docker_logs(container: str, since_iso: str) -> str:
    rc, out, err = run(
        ["docker", "logs", "--timestamps", "--since", since_iso, container],
        timeout=45,
    )
    if rc != 0:
        raise RuntimeError(f"docker logs failed rc={rc}: {err.strip() or out.strip()}")
    return out + (err if "session " in err else "")


def list_microros_nodes(brain_container: str) -> List[str]:
    script = (
        "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 && "
        "ros2 node list --no-daemon --spin-time 5"
    )
    rc, out, err = run(
        ["docker", "exec", brain_container, "bash", "-lc", script],
        timeout=40,
    )
    if rc != 0:
        raise RuntimeError(f"ros2 node list failed rc={rc}: {err.strip() or out.strip()}")
    return [ln.strip() for ln in out.splitlines() if ln.strip().startswith("/")]


def local_image_id(image: str) -> str:
    rc, out, err = run(
        [
            "docker",
            "image",
            "inspect",
            "-f",
            "{{.Id}} created={{.Created}} digests={{json .RepoDigests}}",
            image,
        ],
        timeout=20,
    )
    if rc != 0:
        return f"unavailable: {err.strip() or out.strip()}"
    return out.strip()


def hub_jazzy_digest(timeout: int = 20) -> Optional[str]:
    url = "https://hub.docker.com/v2/repositories/microros/micro-ros-agent/tags/jazzy"
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except (urllib.error.URLError, TimeoutError, json.JSONDecodeError, ValueError):
        return None
    for img in data.get("images") or []:
        if img.get("architecture") == "amd64" and img.get("digest"):
            return img["digest"]
    return data.get("digest")


def parse_session_events(text: str) -> List[dict]:
    events = []
    for raw in text.splitlines():
        m = SESSION_RE.search(raw)
        if not m:
            continue
        ts = None
        dts = DOCKER_TS_RE.match(raw)
        if dts:
            ts = parse_iso(dts.group("ts"))
        if ts is None:
            bts = BRACKET_TS_RE.search(raw)
            if bts:
                ts = datetime.fromtimestamp(float(bts.group(1)), tz=timezone.utc)
        if ts is None:
            ts = utcnow()
        events.append(
            {
                "ts": ts,
                "kind": m.group("kind").lower(),
                "ip": m.group("ip"),
                "port": int(m.group("port")),
                "line": raw[:400],
            }
        )
    return events


class Watchdog:
    def __init__(self, cfg: dict, log: Logger, dry_run: bool) -> None:
        self.cfg = cfg
        self.log = log
        self.dry_run = dry_run
        self.events: Deque[dict] = deque()
        self.last_xrce: Dict[str, datetime] = {}
        self.last_log_ts = utcnow()
        self.storm_since: Dict[str, datetime] = {}
        self.stale_since: Dict[str, datetime] = {}
        self.last_restart: Optional[datetime] = None
        self.last_hub_check: Optional[datetime] = None
        self.lookback_done = False

    def disabled(self) -> bool:
        return Path(self.cfg["disable_file"]).exists()

    def clients(self) -> List[dict]:
        return list(self.cfg.get("clients") or [])

    def node_to_ip(self) -> Dict[str, str]:
        return {c["node"]: c["ip"] for c in self.clients() if c.get("node") and c.get("ip")}

    def ingest(self, events: Iterable[dict]) -> None:
        for ev in events:
            self.events.append(ev)
            kind = ev["kind"]
            if kind in ("established", "re-established", "closed"):
                prev = self.last_xrce.get(ev["ip"])
                if prev is None or ev["ts"] >= prev:
                    self.last_xrce[ev["ip"]] = ev["ts"]
        horizon = utcnow().timestamp() - max(
            int(self.cfg["storm_confirm_s"]) + int(self.cfg["storm_window_s"]),
            int(self.cfg["log_lookback_s"]),
        ) - 60
        while self.events and self.events[0]["ts"].timestamp() < horizon:
            self.events.popleft()

    def pull_logs(self) -> None:
        if not self.lookback_done:
            since = utcnow().timestamp() - int(self.cfg["log_lookback_s"])
            since_dt = datetime.fromtimestamp(since, tz=timezone.utc)
            self.lookback_done = True
        else:
            # overlap a few seconds so we do not miss lines around the cursor
            since_dt = self.last_log_ts
            since_dt = datetime.fromtimestamp(since_dt.timestamp() - 5, tz=timezone.utc)
        text = docker_logs(self.cfg["container"], since_dt.strftime("%Y-%m-%dT%H:%M:%S.%fZ"))
        events = parse_session_events(text)
        if events:
            self.last_log_ts = max(self.last_log_ts, max(ev["ts"] for ev in events))
        else:
            self.last_log_ts = utcnow()
        self.ingest(events)

    def storm_ips(self, now: datetime) -> List[Tuple[str, int, float]]:
        window = int(self.cfg["storm_window_s"])
        min_n = int(self.cfg["storm_min_reestablishes"])
        cutoff = now.timestamp() - window
        counts: Dict[str, int] = defaultdict(int)
        for ev in self.events:
            if ev["kind"] == "re-established" and ev["ts"].timestamp() >= cutoff:
                counts[ev["ip"]] += 1
        found = []
        for ip, n in sorted(counts.items()):
            if n >= min_n:
                found.append((ip, n, n / float(window)))
        return found

    def confirmed_storm(self, now: datetime) -> Optional[str]:
        confirm = int(self.cfg["storm_confirm_s"])
        active = {ip for ip, _, _ in self.storm_ips(now)}
        for ip in list(self.storm_since):
            if ip not in active:
                del self.storm_since[ip]
        for ip, n, rate in self.storm_ips(now):
            self.storm_since.setdefault(ip, now)
            held = (now - self.storm_since[ip]).total_seconds()
            if held >= confirm:
                return (
                    f"re-establish storm: {ip} had {n} re-establishes in "
                    f"{self.cfg['storm_window_s']}s ({rate:.2f}/s) for {held:.0f}s"
                )
        return None

    def confirmed_stale(self, now: datetime) -> Optional[str]:
        """Flag advertised micro-ROS nodes whose board IP does not answer ping.

        XRCE session establish/close logs are event-based: a healthy client
        may stay silent for hours after 'session established'. Do not treat
        a quiet but reachable session as stale. The leak we actually saw is
        a Fast DDS participant left behind after the board is gone.
        """
        try:
            nodes = set(list_microros_nodes(self.cfg["brain_container"]))
        except RuntimeError as exc:
            self.log.log("WARN", f"node list failed: {exc}")
            return None
        mapping = self.node_to_ip()
        stale_reasons = []
        healthy = []
        for node, ip in mapping.items():
            if node not in nodes:
                self.stale_since.pop(node, None)
                continue
            last = self.last_xrce.get(ip)
            age = None if last is None else (now - last).total_seconds()
            last_s = "never" if last is None else f"{age:.0f}s ago"
            reachable = ping_ok(ip, int(self.cfg["ping_timeout_s"]))
            if reachable:
                self.stale_since.pop(node, None)
                healthy.append(node)
                continue
            self.stale_since.setdefault(node, now)
            held = (now - self.stale_since[node]).total_seconds()
            stale_reasons.append(
                (
                    held,
                    f"{node} advertised, ip {ip} unreachable, last_xrce={last_s}",
                )
            )
        confirm = int(self.cfg["stale_confirm_s"])
        confirmed = [f"{reason} (held {held:.0f}s)" for held, reason in stale_reasons if held >= confirm]
        if not confirmed:
            return None
        if healthy and self.cfg.get("stale_spare_healthy", True):
            # A board that is off or out of Wi-Fi range is not an agent fault. Every client shares this
            # agent, so restarting it to tidy one leftover participant drops the live sessions of every
            # healthy board (2026-12-07: Rover's drive board went out of range mid-run and the restart
            # killed the ProS3 lidar session). Leave the leftover until no live board would be hit.
            key = ",".join(sorted(n for n in mapping if n in self.stale_since))
            if getattr(self, "_spared_key", None) != key:
                self._spared_key = key
                self.log.log("INFO", "stale participants left alone (live clients share the agent: "
                             + ", ".join(sorted(healthy)) + "): " + "; ".join(confirmed))
            return None
        self._spared_key = None
        return "stale micro-ROS participants: " + "; ".join(confirmed)

    def cooldown_ok(self, now: datetime) -> bool:
        if self.last_restart is None:
            return True
        return (now - self.last_restart).total_seconds() >= int(self.cfg["restart_cooldown_s"])

    def restart_agent(self, reason: str) -> None:
        now = utcnow()
        if not self.cooldown_ok(now):
            left = int(self.cfg["restart_cooldown_s"] - (now - self.last_restart).total_seconds())
            self.log.log("INFO", f"restart skipped (cooldown {left}s left): {reason}")
            return
        if self.disabled():
            self.log.log("INFO", f"restart skipped (disable file present): {reason}")
            return
        if self.dry_run:
            self.log.log("INFO", f"DRY-RUN would restart {self.cfg['container']}: {reason}")
            self.last_restart = now
            return
        self.log.log("WARN", f"restarting {self.cfg['container']}: {reason}")
        rc, out, err = run(["docker", "restart", self.cfg["container"]], timeout=60)
        self.last_restart = now
        if rc != 0:
            self.log.log("ERROR", f"docker restart failed rc={rc}: {err.strip() or out.strip()}")
            return
        # Wait until the container is running again.
        deadline = time.time() + 30
        status = "unknown"
        while time.time() < deadline:
            rc, out, err = run(
                ["docker", "inspect", "-f", "{{.State.Status}} {{.State.StartedAt}}", self.cfg["container"]],
                timeout=15,
            )
            status = out.strip() if rc == 0 else err.strip()
            if rc == 0 and out.split() and out.split()[0] == "running":
                break
            time.sleep(1)
        self.log.log("INFO", f"restart complete: {status}")
        # Reset confirmation windows; keep last_xrce until new logs arrive.
        self.storm_since.clear()
        self.stale_since.clear()
        self.lookback_done = False

    def check_image(self) -> None:
        now = utcnow()
        interval = int(self.cfg["hub_check_interval_s"])
        if self.last_hub_check and (now - self.last_hub_check).total_seconds() < interval:
            return
        self.last_hub_check = now
        local = local_image_id(self.cfg["image"])
        self.log.log("INFO", f"local {self.cfg['image']}: {local}")
        digest = hub_jazzy_digest()
        if not digest:
            self.log.log("INFO", "Docker Hub jazzy digest unavailable (no auto-pull)")
            return
        local_id = local.split()[0] if local else ""
        if digest.replace("sha256:", "") in local_id.replace("sha256:", "") or local_id.endswith(
            digest.replace("sha256:", "")[:12]
        ):
            self.log.log("INFO", f"running image matches Docker Hub jazzy digest {digest}")
        else:
            self.log.log(
                "INFO",
                f"Docker Hub jazzy digest is {digest}; local={local_id}. "
                "Not auto-pulling: a newer tag may still leak Fast DDS "
                "participants after CLIENT_DEAD_TIME. Compare before upgrading.",
            )

    def tick(self) -> Optional[str]:
        if self.disabled():
            self.log.log("INFO", f"disabled via {self.cfg['disable_file']}")
            return None
        now = utcnow()
        self.pull_logs()
        reason = self.confirmed_storm(now) or self.confirmed_stale(now)
        if reason:
            self.restart_agent(reason)
        return reason

    def loop(self) -> None:
        self.log.log(
            "INFO",
            f"watchdog start container={self.cfg['container']} "
            f"interval={self.cfg['poll_interval_s']}s dry_run={self.dry_run}",
        )
        self.check_image()
        interval = int(self.cfg["poll_interval_s"])
        while True:
            try:
                self.tick()
            except Exception as exc:  # noqa: BLE001 — keep the service alive
                self.log.log("ERROR", f"tick failed: {exc!r}")
            self.check_image()
            time.sleep(interval)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Restart microros-agent on session storms or stale participants")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG), help="JSON config path")
    parser.add_argument("--once", action="store_true", help="Run a single check and exit")
    parser.add_argument("--dry-run", action="store_true", help="Detect and log, but do not restart")
    parser.add_argument("--interval", type=int, default=None, help="Override poll interval seconds")
    args = parser.parse_args(argv)

    cfg = load_config(Path(args.config))
    if args.interval:
        cfg["poll_interval_s"] = args.interval
    log = Logger(cfg.get("log_file") or "")
    wd = Watchdog(cfg, log, dry_run=args.dry_run)
    if args.once:
        try:
            wd.check_image()
            reason = wd.tick()
        except Exception as exc:  # noqa: BLE001
            log.log("ERROR", f"once failed: {exc!r}")
            return 1
        if reason:
            log.log("INFO", f"once result: {reason}")
        else:
            log.log("INFO", "once result: healthy (no confirmed storm or stale participant)")
        return 0
    wd.loop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
