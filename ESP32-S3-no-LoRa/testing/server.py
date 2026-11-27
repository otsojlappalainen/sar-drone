"""Local USB console logger, multi-scan SourceTracker (Wi-Fi categorization +
MAC-rotation linking), Differential-RSSI Bayesian localizer, and web server.

Not final product — bench test / debug utility.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import queue
import re
import signal
import statistics
import threading
import time
from urllib.parse import urlsplit

import serial
from serial.tools import list_ports

ROOT = Path(__file__).resolve().parent
LOGS_DIR = ROOT / "logs"
ALLOWED_CMD = re.compile(
    r"(?:"
    r"HOP|PAUSE|RESUME|STATUS|NMEA (?:ON|OFF)|CH (?:[1-9]|1[0-3])|"
    r"DWELL (?:[5-9][0-9]|[1-4][0-9]{2}|500)|"
    r"BAUD (?:9600|38400|57600|115200|230400)|"
    r"LORA (?:PING|BEACON (?:ON|OFF)|STREAM (?:ON|OFF)|MODE (?:RX|IDLE)|SF (?:[7-9]|1[0-2])|PWR (?:[2-9]|1[0-9]|2[0-2])|FREQ \d{3}(?:\.\d{1,3})?)"
    r")\Z"
)
ALLOWED_LORA_TX = re.compile(r"LORA TX [\x20-\x7E]{1,180}\Z")
SPEC_MIN_MHZ = 2400
SPEC_MAX_MHZ = 2484
SPEC_BINS = SPEC_MAX_MHZ - SPEC_MIN_MHZ + 1

BLE_COMPANIES: dict[int, str] = {
    0x0006: "Microsoft",
    0x000F: "Broadcom",
    0x0046: "MediaTek",
    0x004C: "Apple",
    0x0059: "Nordic",
    0x006B: "Polar",
    0x0075: "Samsung",
    0x0087: "Garmin",
    0x009F: "Suunto",
    0x00D2: "Dialog",
    0x00E0: "Google",
    0x010F: "HiSilicon",
    0x0131: "Cypress",
    0x0157: "Amazfit",
    0x0171: "Amazon",
    0x01DA: "Logitech",
    0x022B: "Tesla",
    0x02E5: "Espressif",
    0x0310: "Fitbit",
    0x038F: "Xiaomi",
    0x0499: "Ruuvi",
    0x058E: "Meta",
}

APPLE_TYPES: dict[int, str] = {
    0x02: "iBeacon",
    0x05: "AirDrop",
    0x07: "AirPods / Audio",
    0x09: "AirPlay",
    0x0C: "Handoff",
    0x0F: "Nearby Action",
    0x10: "iPhone / iPad",
    0x12: "Find My / AirTag",
}

BLE_SERVICES: dict[str, str] = {
    "FE2C": "Google Fast Pair",
    "FE9F": "Google Nearby",
    "FEAA": "Eddystone",
    "FEED": "Tile Tracker",
    "FD6F": "Exposure / Contact",
    "180D": "Heart Rate",
    "180F": "Battery",
}

ENV_PATH_LOSS: dict[str, tuple[float, float]] = {
    "open": (2.2, 6.0),
    "forest": (3.2, 7.5),
    "indoor": (3.6, 8.5),
}


def detect_esp32_port() -> str | None:
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid in (0x303A, 0x2886):
            return p.device
    for p in ports:
        desc = f"{p.description or ''} {p.manufacturer or ''}".lower()
        if any(k in desc for k in ("esp32", "xiao", "jtag", "usb serial device")):
            return p.device
    return None


def enrich_ble_device(raw: dict) -> dict:
    d = raw.copy()
    cid = d.get("company_id")
    vendor = BLE_COMPANIES.get(cid) if cid is not None else None
    atype = d.get("apple_type")
    sub = APPLE_TYPES.get(atype) if (cid == 0x004C and atype is not None) else None
    svc = BLE_SERVICES.get(str(d.get("service_uuid") or "").upper())

    name = d.get("name")
    if name:
        label = f"{name} ({vendor})" if vendor and vendor.lower() not in name.lower() else name
    elif vendor and sub:
        label = f"{vendor} · {sub}"
    elif vendor and svc:
        label = f"{vendor} · {svc}"
    elif vendor:
        label = f"{vendor} BLE"
    elif svc:
        label = svc
    else:
        label = d.get("mac", "BLE Device")

    d["vendor"] = vendor
    d["label"] = label
    d["proto"] = "ble"
    d["category"] = "ble"
    return d


def enrich_wifi_device(raw: dict, ap_names: dict[str, str]) -> dict:
    d = raw.copy()
    cat = d.get("category")
    if not cat:
        if d.get("ssid"):
            cat = "router"
        elif d.get("probe"):
            cat = "probe"
        else:
            cat = "client"
    d["category"] = cat
    d["proto"] = "wifi"

    ssid = d.get("ssid")
    bssid = d.get("bssid")
    ap_ssid = ap_names.get(bssid) if bssid else None

    if cat == "router":
        label = ssid if ssid else f"Hidden Router · {d.get('mac', '')[-8:]}"
    elif cat == "probe":
        fp = d.get("fp")
        label = f"Searching Phone ({fp})" if fp else f"Probe · {d.get('mac', '')[-8:]}"
    elif cat == "client":
        short_mac = d.get("mac", "")[-8:]
        label = f"Device on {ap_ssid} ({short_mac})" if ap_ssid else f"Wi-Fi Device · {d.get('mac', '')}"
    elif cat == "direct":
        label = f"Direct Link · {d.get('mac', '')[-8:]}"
    else:
        label = ssid or d.get("mac", "Wi-Fi")

    d["label"] = label
    return d


def meters_offset(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
    dy = (lat - lat0) * 111320.0
    dx = (lon - lon0) * 111320.0 * math.cos(math.radians(lat0))
    return dx, dy


def offset_to_latlon(lat0: float, lon0: float, dx: float, dy: float) -> tuple[float, float]:
    lat = lat0 + dy / 111320.0
    lon = lon0 + dx / (111320.0 * max(0.01, math.cos(math.radians(lat0))))
    return lat, lon


class SourceTracker:
    """Tracks individual Wi-Fi & BLE sources across scans, recording RSSI
    timelines and linking randomized MAC rotations via IE/BLE fingerprints."""

    def __init__(self):
        self.next_id = 1
        self.sources: dict[str, dict] = {}       # source_id -> record
        self.mac_to_source: dict[str, str] = {}  # f"{proto}:{mac}" -> source_id
        self.ap_names: dict[str, str] = {}       # router mac -> ssid

    def _create_source(self, dev: dict, now: float) -> dict:
        sid = f"S-{self.next_id:02d}"
        self.next_id += 1
        src = {
            "id": sid,
            "proto": dev["proto"],
            "category": dev["category"],
            "label": dev["label"],
            "primary_mac": dev["mac"],
            "macs": [dev["mac"]],
            "fp": dev.get("fp"),
            "company_id": dev.get("company_id"),
            "apple_type": dev.get("apple_type"),
            "addr_type": dev.get("addr_type"),
            "local_mac": dev.get("local_mac", False),
            "freq_mhz": dev.get("freq_mhz", 2426),
            "ch": dev.get("ch"),
            "ssid": dev.get("ssid"),
            "tx_power": dev.get("tx_power"),
            "last_seq": dev.get("seq"),
            "first_seen": now,
            "last_seen": now,
            "scans": 0,
            "packets": 0,
            "bleed_filtered": 0,
            "rssi": dev["rssi"],
            "best_rssi": dev["rssi"],
            "history": [],  # list of [ts, rssi]
            "last_hist_ts": 0.0,
        }
        self.sources[sid] = src
        self.mac_to_source[f"{dev['proto']}:{dev['mac']}"] = sid
        return src

    def _find_rotation_candidate(self, dev: dict, now: float) -> dict | None:
        """Attempt to link a newly-seen randomized MAC to an existing TrackedSource."""
        proto = dev["proto"]
        fp = dev.get("fp")
        if not fp:
            return None

        best_src = None
        best_score = 1e9

        if proto == "wifi" and dev.get("category") == "probe" and dev.get("local_mac"):
            seq_new = dev.get("seq")
            for src in self.sources.values():
                if src["proto"] != "wifi" or src["category"] != "probe":
                    continue
                if src.get("fp") != fp:
                    continue
                age = now - src["last_seen"]
                if age < 2.0 or age > 180.0:
                    continue
                drssi = abs(dev["rssi"] - src["rssi"])
                if drssi > 12:
                    continue
                # Sequence number continuity bonus
                seq_bonus = 0.0
                if seq_new is not None and src.get("last_seq") is not None:
                    dseq = (seq_new - src["last_seq"]) % 4096
                    if 0 < dseq < 80:
                        seq_bonus = -5.0
                score = drssi + age * 0.05 + seq_bonus
                if score < best_score:
                    best_score = score
                    best_src = src

        elif proto == "ble" and dev.get("addr_type") == "rpa":
            for src in self.sources.values():
                if src["proto"] != "ble" or src.get("addr_type") != "rpa":
                    continue
                if src.get("fp") != fp or src.get("company_id") != dev.get("company_id"):
                    continue
                if src.get("apple_type") != dev.get("apple_type"):
                    continue
                age = now - src["last_seen"]
                # Only link if previous RPA went quiet (5..90s) and RSSI matches closely
                if age < 5.0 or age > 90.0:
                    continue
                drssi = abs(dev["rssi"] - src["rssi"])
                if drssi > 8:
                    continue
                score = drssi + age * 0.05
                if score < best_score:
                    best_score = score
                    best_src = src

        return best_src

    def ingest_batch(self, raw_list: list[dict], proto: str, now: float) -> list[dict]:
        # First pass: learn router SSIDs so connected clients get friendly labels
        if proto == "wifi":
            for d in raw_list:
                if d.get("ssid") and d.get("mac"):
                    self.ap_names[d["mac"]] = d["ssid"]

        updated_sources = []
        for raw in raw_list:
            dev = enrich_ble_device(raw) if proto == "ble" else enrich_wifi_device(raw, self.ap_names)
            mkey = f"{proto}:{dev['mac']}"
            sid = self.mac_to_source.get(mkey)
            src = self.sources.get(sid) if sid else None

            if src is None:
                cand = self._find_rotation_candidate(dev, now)
                if cand is not None:
                    src = cand
                    if dev["mac"] not in src["macs"]:
                        src["macs"].append(dev["mac"])
                    self.mac_to_source[mkey] = src["id"]
                else:
                    src = self._create_source(dev, now)

            # Promote category if stronger role evidence arrives (router > client > probe)
            prio = {"router": 4, "client": 3, "direct": 2, "probe": 1, "other": 0, "ble": 3}
            if prio.get(dev["category"], 0) >= prio.get(src["category"], 0):
                src["category"] = dev["category"]
                src["label"] = dev["label"]

            src["primary_mac"] = dev["mac"]
            src["freq_mhz"] = dev.get("freq_mhz", src["freq_mhz"])
            if dev.get("ch") is not None:
                src["ch"] = dev["ch"]
            if dev.get("ssid"):
                src["ssid"] = dev["ssid"]
            if dev.get("fp"):
                src["fp"] = dev["fp"]
            if dev.get("tx_power") is not None:
                src["tx_power"] = dev["tx_power"]
            if dev.get("seq") is not None:
                src["last_seq"] = dev["seq"]

            src["rssi"] = dev["rssi"]
            if dev["rssi"] > src["best_rssi"]:
                src["best_rssi"] = dev["rssi"]
            src["packets"] = max(src["packets"], int(dev.get("packets", 0)))
            src["bleed_filtered"] = int(dev.get("bleed_filtered", 0))
            src["last_seen"] = now
            src["scans"] += 1

            # Record RSSI timeline at ~1.6 Hz (60 samples = ~36s live sparkline)
            if now - src["last_hist_ts"] >= 0.6:
                src["history"].append(int(dev["rssi"]))
                src["history"] = src["history"][-60:]
                src["last_hist_ts"] = now

            updated_sources.append(src)

        # Prune sources unseen for > 3 minutes to keep memory tidy
        stale_ids = [sid for sid, s in self.sources.items() if now - s["last_seen"] > 180.0]
        for sid in stale_ids:
            s = self.sources.pop(sid)
            for m in s["macs"]:
                self.mac_to_source.pop(f"{s['proto']}:{m}", None)

        return updated_sources

    def list_active(self, now: float, max_age_s: float = 25.0) -> list[dict]:
        out = []
        for s in self.sources.values():
            age = now - s["last_seen"]
            if age > max_age_s:
                continue
            hist = s["history"]
            trend = "steady"
            if len(hist) >= 4:
                early = statistics.mean(hist[: len(hist) // 2])
                late = statistics.mean(hist[len(hist) // 2 :])
                if late - early >= 4.0:
                    trend = "closer"
                elif early - late >= 4.0:
                    trend = "farther"
            out.append({
                "id": s["id"],
                "proto": s["proto"],
                "category": s["category"],
                "label": s["label"],
                "mac": s["primary_mac"],
                "mac_count": len(s["macs"]),
                "fp": s["fp"],
                "freq_mhz": s["freq_mhz"],
                "ch": s["ch"],
                "ssid": s["ssid"],
                "tx_power": s["tx_power"],
                "rssi": s["rssi"],
                "best_rssi": s["best_rssi"],
                "bleed_filtered": s["bleed_filtered"],
                "tracked_s": round(max(0.0, s["last_seen"] - s["first_seen"])),
                "age_s": round(age, 1),
                "scans": s["scans"],
                "trend": trend,
                "history": list(hist),
            })
        out.sort(key=lambda x: (x["age_s"] > 12.0, -x["rssi"]))
        return out


class TargetLocalizer:
    """Differential-RSSI + Bayesian spatial grid localizer for a moving receiver."""

    def __init__(self):
        self.mode: str = "off"          # "off" | "source" | "forest"
        self.source_id: str | None = None
        self.target_label: str = ""
        self.env: str = "forest"
        self.samples: list[dict] = []
        self._last_sample_ts: float = 0.0

    def set_target(self, mode: str, source_id: str | None = None, label: str = ""):
        self.mode = mode
        self.source_id = source_id
        self.target_label = label or source_id or ("All Unknown (Forest)" if mode == "forest" else "")
        self.samples.clear()
        self._last_sample_ts = 0.0

    def set_env(self, env: str):
        if env in ENV_PATH_LOSS:
            self.env = env

    def matches_source(self, src: dict) -> bool:
        if self.mode == "off":
            return False
        if self.mode == "forest":
            return src["category"] in ("ble", "probe")
        return src["id"] == self.source_id

    def observe(self, lat: float, lon: float, rssi: float, tx_power: float | None, now: float):
        if self.samples:
            last = self.samples[-1]
            dx, dy = meters_offset(last["lat"], last["lon"], lat, lon)
            if math.hypot(dx, dy) < 2.5:
                if now - self._last_sample_ts < 1.0:
                    return
                last["rssi"] = round(0.7 * last["rssi"] + 0.3 * rssi, 1)
                last["ts"] = now
                if tx_power is not None:
                    last["tx_power"] = tx_power
                self._last_sample_ts = now
                return

        self.samples.append({
            "lat": lat,
            "lon": lon,
            "rssi": float(rssi),
            "tx_power": float(tx_power) if tx_power is not None else None,
            "ts": now,
        })
        self.samples = self.samples[-120:]
        self._last_sample_ts = now

    def compute(self) -> dict:
        if self.mode == "off":
            return {"mode": "off", "env": self.env}

        n_pts = len(self.samples)
        if n_pts == 0:
            return {
                "mode": self.mode,
                "source_id": self.source_id,
                "env": self.env,
                "label": self.target_label,
                "samples": 0,
                "baseline_m": 0.0,
                "status": "Waiting for GPS fix and target signal",
                "estimate": None,
                "heatmap": [],
            }

        lat0 = sum(s["lat"] for s in self.samples) / n_pts
        lon0 = sum(s["lon"] for s in self.samples) / n_pts
        pts = []
        max_span = 0.0
        for s in self.samples:
            x, y = meters_offset(lat0, lon0, s["lat"], s["lon"])
            pts.append((x, y, s["rssi"], s["tx_power"]))
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                d = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
                if d > max_span:
                    max_span = d

        n_exp, sigma = ENV_PATH_LOSS.get(self.env, (3.2, 7.5))
        tx_vals = [p[3] for p in pts if p[3] is not None]
        p0 = (sum(tx_vals) / len(tx_vals)) if tx_vals else -59.0

        best_rssi = max(p[2] for p in pts)
        est_r = min(180.0, max(25.0, 10.0 ** ((p0 - best_rssi) / (10.0 * n_exp))))
        if n_pts >= 3 and max_span >= 12.0:
            half_extent = min(220.0, max(50.0, max_span * 1.1 + est_r * 0.6))
        else:
            half_extent = min(220.0, max(55.0, max_span * 0.8 + est_r * 1.1))

        grid_n = 31
        step = (2.0 * half_extent) / (grid_n - 1)
        mean_rssi = sum(p[2] for p in pts) / n_pts
        sigma_diff = max(3.5, sigma * 0.6)

        cells = []
        max_log_l = -1e18

        for iy in range(grid_n):
            gy = -half_extent + iy * step
            for ix in range(grid_n):
                gx = -half_extent + ix * step
                preds = []
                for (px, py, rssi, _) in pts:
                    d = max(1.5, math.hypot(gx - px, gy - py))
                    preds.append(-10.0 * n_exp * math.log10(d))

                log_l = 0.0
                if n_pts >= 2 and max_span >= 6.0:
                    mean_pred = sum(preds) / n_pts
                    for idx, (_, _, rssi, _) in enumerate(pts):
                        err = (rssi - mean_rssi) - (preds[idx] - mean_pred)
                        log_l -= 0.5 * (err / sigma_diff) ** 2
                    abs_err = mean_rssi - (p0 + mean_pred)
                    log_l -= 0.25 * (abs_err / (sigma * 1.5)) ** 2
                else:
                    for idx, (_, _, rssi, _) in enumerate(pts):
                        err = rssi - (p0 + preds[idx])
                        log_l -= 0.5 * (err / (sigma * 1.1)) ** 2

                if log_l > max_log_l:
                    max_log_l = log_l
                cells.append((gx, gy, log_l))

        weighted = []
        peak_cells = []
        for gx, gy, ll in cells:
            w = math.exp(max(-25.0, ll - max_log_l))
            weighted.append((gx, gy, w))
            if w >= 0.55:
                peak_cells.append((gx, gy, w))

        pw_sum = sum(w for _, _, w in peak_cells) or 1.0
        est_x = sum(gx * w for gx, gy, w in peak_cells) / pw_sum
        est_y = sum(gy * w for gx, gy, w in peak_cells) / pw_sum
        var_r = sum(((gx - est_x) ** 2 + (gy - est_y) ** 2) * w for gx, gy, w in peak_cells) / pw_sum
        uncert_m = round(max(step * 0.5, math.sqrt(var_r)), 1)
        est_lat, est_lon = offset_to_latlon(lat0, lon0, est_x, est_y)

        heatmap = []
        for gx, gy, w in weighted:
            if w >= 0.35:
                clat, clon = offset_to_latlon(lat0, lon0, gx, gy)
                heatmap.append([round(clat, 6), round(clon, 6), round(w, 2)])

        if max_span < 10.0:
            status = f"Range ring only · move >10 m to triangulate ({round(max_span, 1)} m moved)"
        else:
            status = f"Triangulating · {n_pts} points over {round(max_span, 0):.0f} m"

        return {
            "mode": self.mode,
            "source_id": self.source_id,
            "env": self.env,
            "label": self.target_label,
            "samples": n_pts,
            "baseline_m": round(max_span, 1),
            "cell_radius_m": round(step * 0.65, 1),
            "status": status,
            "estimate": {
                "lat": round(est_lat, 6),
                "lon": round(est_lon, 6),
                "uncertainty_m": uncert_m,
            },
            "heatmap": heatmap,
        }


class TestBenchState:
    def __init__(self, port: str | None):
        self.lock = threading.RLock()
        self.port = port or "AUTO"
        self.connected = False
        self.error: str | None = "Waiting for ESP32-S3 USB serial..."
        self.started = time.time()
        self.last_rx = 0.0
        self.hello: dict = {}
        self.gnss: dict = {}
        self.rf: dict = {}
        self.lora: dict = {}
        self.lora_packets: list[dict] = []
        self.lora_history: list[dict] = []
        self.lora_link: dict = {
            "node": None,
            "last_seq": None,
            "rx_seq_ok": 0,
            "lost": 0,
            "crc_err_base": None,
            "crc_err": 0,
            "loss_pct": 0.0,
        }
        self.peak_bins: list[float | None] = [None] * SPEC_BINS
        self.track: list[list[float]] = []
        self.nmea_lines: list[dict] = []
        self.messages: list[dict] = []
        self.log_file: str = ""
        self.tracker = SourceTracker()
        self.localizer = TargetLocalizer()

    def add_message(self, text: str):
        with self.lock:
            self.messages.append({"at": time.time(), "text": text[:300]})
            self.messages = self.messages[-15:]

    def reset_peak_hold(self):
        with self.lock:
            self.peak_bins = [None] * SPEC_BINS

    def clear_track(self):
        with self.lock:
            self.track.clear()

    def reset_lora_stats(self):
        with self.lock:
            self.lora_history.clear()
            self.lora_packets.clear()
            crc_now = int(self.lora.get("rx_errors") or 0)
            self.lora_link = {
                "node": None,
                "last_seq": None,
                "rx_seq_ok": 0,
                "lost": 0,
                "crc_err_base": crc_now,
                "crc_err": 0,
                "loss_pct": 0.0,
            }

    def _feed_localizer(self, updated_sources: list[dict], now: float):
        if self.localizer.mode == "off":
            return
        g = self.gnss
        if not (g.get("has_fix") and g.get("lat") is not None and g.get("lon") is not None):
            return
        lat, lon = float(g["lat"]), float(g["lon"])
        for src in updated_sources:
            if self.localizer.matches_source(src):
                self.localizer.observe(lat, lon, float(src["rssi"]), src.get("tx_power"), now)

    def ingest(self, record: dict, now: float | None = None):
        now = time.time() if now is None else now
        kind = record.get("kind")
        with self.lock:
            self.last_rx = now
            if kind == "hello":
                self.hello = record.copy()
            elif kind == "gnss":
                self.gnss = record.copy()
                lat = record.get("lat")
                lon = record.get("lon")
                if record.get("has_fix") and lat is not None and lon is not None:
                    pt = [round(float(lat), 7), round(float(lon), 7)]
                    if not self.track or (
                        abs(self.track[-1][0] - pt[0]) > 1e-6
                        or abs(self.track[-1][1] - pt[1]) > 1e-6
                    ):
                        self.track.append(pt)
                        self.track = self.track[-500:]
            elif kind == "nmea":
                raw = str(record.get("raw", "")).strip()
                if raw:
                    self.nmea_lines.append({"at": now, "raw": raw})
                    self.nmea_lines = self.nmea_lines[-80:]
            elif kind == "rf":
                prev_bins = self.rf.get("bins_dbm")
                self.rf = record.copy()
                bins = record.get("bins_dbm") or []
                if not bins and prev_bins:
                    self.rf["bins_dbm"] = prev_bins
                    bins = prev_bins
                for i in range(min(len(bins), SPEC_BINS)):
                    val = bins[i]
                    if val is not None:
                        fval = float(val)
                        cur = self.peak_bins[i]
                        if cur is None or fval > cur:
                            self.peak_bins[i] = round(fval, 1)
            elif kind == "devices":
                updated = self.tracker.ingest_batch(record.get("list") or [], "wifi", now)
                self._feed_localizer(updated, now)
            elif kind == "ble":
                updated = self.tracker.ingest_batch(record.get("list") or [], "ble", now)
                self._feed_localizer(updated, now)
            elif kind == "lora":
                self.lora = record.copy()
                crc_now = int(record.get("rx_errors") or 0)
                if self.lora_link["crc_err_base"] is None:
                    self.lora_link["crc_err_base"] = crc_now
                self.lora_link["crc_err"] = max(0, crc_now - self.lora_link["crc_err_base"])
                total_exp = self.lora_link["rx_seq_ok"] + self.lora_link["lost"]
                if total_exp > 0:
                    self.lora_link["loss_pct"] = round(100.0 * self.lora_link["lost"] / total_exp, 1)
            elif kind == "lora_pkt":
                pkt = record.copy()
                pkt["at"] = now
                self.lora_packets.append(pkt)
                self.lora_packets = self.lora_packets[-50:]
                if pkt.get("dir") == "rx":
                    gap = 0
                    text = str(pkt.get("text") or "")
                    parts = text.split("|", 3)
                    if len(parts) >= 3 and parts[0] in ("G", "S", "W", "B") and parts[2].isdigit():
                        node = parts[1]
                        seq = int(parts[2])
                        lk = self.lora_link
                        if lk["node"] != node or lk["last_seq"] is None or seq < lk["last_seq"]:
                            # New node or drone rebooted: start fresh sequence window
                            lk["node"] = node
                            lk["last_seq"] = seq
                            lk["rx_seq_ok"] += 1
                        elif seq > lk["last_seq"]:
                            gap = seq - lk["last_seq"] - 1
                            if gap <= 100:
                                lk["lost"] += gap
                            lk["last_seq"] = seq
                            lk["rx_seq_ok"] += 1
                        total_exp = lk["rx_seq_ok"] + lk["lost"]
                        lk["loss_pct"] = round(100.0 * lk["lost"] / max(1, total_exp), 1)
                    if pkt.get("rssi") is not None:
                        self.lora_history.append({
                            "at": round(now, 2),
                            "rssi": float(pkt["rssi"]),
                            "snr": float(pkt["snr"]) if pkt.get("snr") is not None else None,
                            "gap": gap,
                        })
                        self.lora_history = self.lora_history[-120:]
            elif kind == "error":
                self.add_message(str(record.get("message", "ESP32 error")))

    def snapshot(self) -> dict:
        now = time.time()
        with self.lock:
            sources = self.tracker.list_active(now)
            counts = {"router": 0, "client": 0, "probe": 0, "direct": 0, "ble": 0}
            rotations = 0
            for s in sources:
                cat = s["category"]
                if cat in counts:
                    counts[cat] += 1
                if s["mac_count"] > 1:
                    rotations += s["mac_count"] - 1
            rf_out = self.rf.copy()
            # When receiving via LoRa (no raw 85-bin array), synthesize spectrum from active Wi-Fi sources
            if not (rf_out.get("bins_dbm")):
                noise = float(rf_out.get("noise_floor_dbm") or -95.0)
                synth: list[float] = [noise] * SPEC_BINS
                has_wifi = False
                for s in sources:
                    if s["proto"] != "wifi" or not s.get("ch"):
                        continue
                    has_wifi = True
                    center = 2407 + 5 * int(s["ch"])
                    rssi = float(s["rssi"])
                    for df in range(-10, 11):
                        f = center + df
                        if SPEC_MIN_MHZ <= f <= SPEC_MAX_MHZ:
                            adf = abs(df)
                            rolloff = (0.25 * adf) if adf <= 7 else (1.75 + 4.0 * (adf - 7))
                            val = rssi - rolloff
                            idx = f - SPEC_MIN_MHZ
                            if val > synth[idx]:
                                synth[idx] = round(val, 1)
                if has_wifi:
                    rf_out["bins_dbm"] = synth
                    for i, v in enumerate(synth):
                        cur = self.peak_bins[i]
                        if cur is None or v > cur:
                            self.peak_bins[i] = round(v, 1)

            return {
                "app": "esp32s3-gnss-rf-ble-tracker",
                "port": self.port,
                "connected": self.connected,
                "error": self.error,
                "now": now,
                "last_rx_age_s": round(now - self.last_rx, 1) if self.last_rx else None,
                "log_file": self.log_file,
                "spec_min_mhz": SPEC_MIN_MHZ,
                "spec_max_mhz": SPEC_MAX_MHZ,
                "hello": self.hello.copy(),
                "gnss": self.gnss.copy(),
                "rf": rf_out,
                "lora": self.lora.copy(),
                "lora_link": self.lora_link.copy(),
                "lora_history": list(self.lora_history),
                "lora_packets": list(reversed(self.lora_packets)),
                "peak_bins_dbm": list(self.peak_bins),
                "sources": sources,
                "counts": counts,
                "mac_rotations_linked": rotations,
                "track": list(self.track),
                "localization": self.localizer.compute(),
            }


def serial_worker(
    requested_port: str | None,
    baud: int,
    state: TestBenchState,
    cmd_queue: queue.Queue[str],
    stop_event: threading.Event,
    log_lock: threading.Lock,
    log_fp,
    show_nmea: bool,
):
    while not stop_event.is_set():
        port = requested_port or detect_esp32_port()
        if not port:
            with state.lock:
                state.connected = False
                state.port = "AUTO"
                state.error = "No ESP32-S3 USB port found. Plug in XIAO ESP32-S3 or pass --port COMx."
            stop_event.wait(1.5)
            continue

        try:
            with state.lock:
                state.port = port
                state.error = f"Opening {port}..."
            with serial.Serial(port, baudrate=baud, timeout=0.2, write_timeout=0.5) as ser:
                with state.lock:
                    state.connected = True
                    state.error = None
                state.add_message(f"Connected to {port} @ {baud}")
                try:
                    ser.write(b"STATUS\n")
                except serial.SerialException:
                    pass

                buf = b""
                while not stop_event.is_set():
                    while True:
                        try:
                            cmd = cmd_queue.get_nowait()
                        except queue.Empty:
                            break
                        ser.write((cmd + "\n").encode("ascii"))

                    chunk = ser.read(2048)
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        raw_line, buf = buf.split(b"\n", 1)
                        text = raw_line.decode("utf-8", errors="replace").strip()
                        if not text:
                            continue
                        if not text.startswith("{"):
                            if show_nmea:
                                print(f"[SERIAL] {text}")
                            continue
                        try:
                            rec = json.loads(text)
                        except json.JSONDecodeError:
                            continue
                        state.ingest(rec)
                        if show_nmea and rec.get("kind") == "nmea":
                            print(f"[NMEA] {rec.get('raw')}")
                        if log_fp:
                            with log_lock:
                                log_fp.write(json.dumps({"ts": time.time(), **rec}) + "\n")
                                log_fp.flush()
        except Exception as exc:
            with state.lock:
                state.connected = False
                state.error = f"{port}: {exc}"
            stop_event.wait(1.5)


def console_printer(state: TestBenchState, stop_event: threading.Event, quiet: bool):
    if quiet:
        return
    while not stop_event.is_set():
        stop_event.wait(2.5)
        if stop_event.is_set():
            break
        snap = state.snapshot()
        ts = datetime.now().strftime("%H:%M:%S")
        if not snap["connected"]:
            print(f"[{ts}] WAIT | {snap['error']}")
            continue

        g = snap["gnss"]
        c = snap["counts"]
        if g.get("has_fix") and g.get("lat") is not None:
            g_str = f"FIX({g.get('fix_mode')}D) {g['lat']:.5f},{g['lon']:.5f} sats={g.get('sats_used')}/{g.get('sats_visible')}"
        else:
            g_str = f"NO-FIX sats={g.get('sats_visible', 0)}"

        l = snap.get("lora") or {}
        lora_str = ""
        if l.get("present"):
            if l.get("enabled"):
                rssi_s = f"{l['inst_rssi_dbm']:.0f}dBm" if l.get("inst_rssi_dbm") is not None else "--"
                lora_str = f" | LoRa {l.get('freq_mhz')}MHz SF{l.get('sf')} {str(l.get('mode', '')).upper()} noise={rssi_s} tx={l.get('tx_count', 0)} rx={l.get('rx_count', 0)}"
            else:
                lora_str = f" | LoRa ERR({l.get('init_code')})"

        print(
            f"[{ts}] GNSS: {g_str} | "
            f"Routers={c['router']} Clients={c['client']} Probes={c['probe']} BLE={c['ble']} "
            f"(linked_rotations={snap['mac_rotations_linked']}){lora_str}"
        )


def make_handler(state: TestBenchState, cmd_queue: queue.Queue[str]):
    dashboard_path = ROOT / "dashboard.html"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _send_json(self, code: int, payload: dict):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path in ("/", "/index.html"):
                body = dashboard_path.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/api/state":
                self._send_json(200, state.snapshot())
            else:
                self._send_json(404, {"error": "Not found"})

        def do_POST(self):
            path = urlsplit(self.path).path
            length = int(self.headers.get("Content-Length", "0") or 0)
            raw = self.rfile.read(min(length, 4096))
            try:
                data = json.loads(raw.decode("utf-8")) if raw else {}
            except json.JSONDecodeError:
                self._send_json(400, {"error": "Invalid JSON"})
                return

            if path == "/api/command":
                raw_cmd = str(data.get("command", "")).strip()
                cmd = raw_cmd.upper()
                if cmd == "RESET_PEAK":
                    state.reset_peak_hold()
                    self._send_json(200, {"ok": True})
                    return
                if cmd == "CLEAR_TRACK":
                    state.clear_track()
                    self._send_json(200, {"ok": True})
                    return
                if cmd == "RESET_LORA_STATS":
                    state.reset_lora_stats()
                    self._send_json(200, {"ok": True})
                    return
                if cmd.startswith("LORA TX "):
                    tx_cmd = "LORA TX " + raw_cmd[8:]
                    if not ALLOWED_LORA_TX.match(tx_cmd):
                        self._send_json(400, {"error": f"Invalid LORA TX payload"})
                        return
                    cmd_queue.put(tx_cmd)
                    self._send_json(200, {"ok": True, "queued": tx_cmd})
                    return
                if not ALLOWED_CMD.match(cmd):
                    self._send_json(400, {"error": f"Disallowed command: {cmd}"})
                    return
                cmd_queue.put(cmd)
                self._send_json(200, {"ok": True, "queued": cmd})
            elif path == "/api/track":
                mode = str(data.get("mode", "off"))
                with state.lock:
                    if mode == "env":
                        state.localizer.set_env(str(data.get("env", "forest")))
                    elif mode in ("off", "source", "forest"):
                        state.localizer.set_target(
                            mode=mode,
                            source_id=data.get("source_id"),
                            label=str(data.get("label", "")),
                        )
                self._send_json(200, {"ok": True})
            else:
                self._send_json(404, {"error": "Not found"})

    return Handler


def main():
    parser = argparse.ArgumentParser(description="ESP32-S3 GNSS + Wi-Fi/BLE/CSI Source Tracker Server")
    parser.add_argument("--port", default=None, help="Serial COM port (default: auto-detect ESP32-S3)")
    parser.add_argument("--baud", type=int, default=115200, help="USB serial baud rate (default: 115200)")
    parser.add_argument("--http-port", type=int, default=8780, help="Local HTTP dashboard port (default: 8780)")
    parser.add_argument("--show-nmea", action="store_true", help="Print raw NMEA sentences in console")
    parser.add_argument("--quiet", action="store_true", help="Disable periodic console summary lines")
    args = parser.parse_args()

    LOGS_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOGS_DIR / f"session_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jsonl"
    log_fp = log_path.open("a", encoding="utf-8")
    log_lock = threading.Lock()

    state = TestBenchState(port=args.port)
    state.log_file = str(log_path)
    cmd_queue: queue.Queue[str] = queue.Queue()
    stop_event = threading.Event()

    def handle_sig(*_):
        stop_event.set()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    worker = threading.Thread(
        target=serial_worker,
        args=(args.port, args.baud, state, cmd_queue, stop_event, log_lock, log_fp, args.show_nmea),
        daemon=True,
    )
    worker.start()

    printer = threading.Thread(target=console_printer, args=(state, stop_event, args.quiet), daemon=True)
    printer.start()

    class ExclusiveHTTPServer(ThreadingHTTPServer):
        allow_reuse_address = False

    httpd = ExclusiveHTTPServer(("127.0.0.1", args.http_port), make_handler(state, cmd_queue))
    httpd.timeout = 0.5

    print("=" * 72)
    print("ESP32-S3 GNSS + Wi-Fi/BLE Multi-Scan Source Tracker (NOT FINAL PRODUCT)")
    print(f"Web dashboard : http://127.0.0.1:{args.http_port}")
    print(f"Serial source : {args.port or 'AUTO-DETECT ESP32-S3'}")
    print(f"Log file      : {log_path}")
    print("Press Ctrl+C to stop.")
    print("=" * 72)

    try:
        while not stop_event.is_set():
            httpd.handle_request()
    finally:
        stop_event.set()
        httpd.server_close()
        log_fp.close()


if __name__ == "__main__":
    main()
