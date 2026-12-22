#!/usr/bin/env python3
"""
LuxDose log & VCD independent measurement analyzer (reused across Labs 3, 4, 5).
"""
import json, re, statistics, sys
from pathlib import Path


def parse_uart_log(path: Path):
    stats = {}
    jitter = {}
    mem = {}
    load_uart = {}
    boot = {}
    last = {}
    evts = []
    pongs = []
    hbs = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if line.startswith("BOOT "):
            boot = dict(re.findall(r"(\w+)=([^\s]+)", line))
        elif line.startswith("STAT "):
            kv = dict(re.findall(r"(\w+)=([^\s]+)", line))
            if "name" in kv:
                stats[kv["name"]] = kv
        elif line.startswith("JITTER "):
            jitter = dict(re.findall(r"(\w+)=([^\s]+)", line))
        elif line.startswith("STACK "):
            m_st = re.search(r"STACK used=(\d+) total=(\d+)", line)
            m_hp = re.search(r"HEAP arena=(\d+) used=(\d+) free=(\d+)", line)
            if m_st:
                mem["stack_used"] = int(m_st.group(1))
                mem["stack_total"] = int(m_st.group(2))
            if m_hp:
                mem["heap_arena"] = int(m_hp.group(1))
                mem["heap_used"] = int(m_hp.group(2))
                mem["heap_free"] = int(m_hp.group(3))
        elif line.startswith("LOAD "):
            load_uart = dict(re.findall(r"(\w+)=([^\s]+)", line))
        elif line.startswith("LAST "):
            last = dict(re.findall(r"(\w+)=([^\s]+)", line))
        elif line.startswith("EVT "):
            evts.append(dict(re.findall(r"(\w+)=([^\s]+)", line)))
        elif line.startswith("PONG "):
            pongs.append(dict(re.findall(r"(\w+)=([^\s]+)", line)))
        elif line.startswith("HB "):
            hbs.append(dict(re.findall(r"(\w+)=([^\s]+)", line)))
    return {
        "boot": boot,
        "stats": stats,
        "jitter": jitter,
        "mem": mem,
        "load_uart": load_uart,
        "last": last,
        "evt_count": len(evts),
        "evts": evts[:10],
        "pong_count": len(pongs),
        "pong_lat_max_us": max((int(p["lat_us"]) for p in pongs if "lat_us" in p), default=0),
        "hb_count": len(hbs),
        "hb_first_ms": int(hbs[0]["ms"]) if hbs else 0,
        "hb_last_ms": int(hbs[-1]["ms"]) if hbs else 0,
    }


def analyze_vcd(path: Path):
    ch_map = {}
    adc_r, key_f, evt_r, store_r, store_f = [], [], [], [], []
    t = 0
    in_hdr = True
    prev_val = {}
    for line in path.open(encoding="utf-8", errors="replace"):
        s = line.strip()
        if not s:
            continue
        if in_hdr:
            if s.startswith("$var"):
                p = s.split()
                ch_map[p[3]] = p[4]
            elif s == "$enddefinitions $end":
                in_hdr = False
            continue
        if s.startswith("#"):
            t = int(s[1:])
        elif s[0] in ("0", "1") and len(s) >= 2:
            sym = s[1:]
            v = int(s[0])
            old = prev_val.get(sym)
            prev_val[sym] = v
            name = ch_map.get(sym, "")
            if name == "ADC" and v == 1 and old == 0:
                adc_r.append(t)
            elif name == "KEY" and v == 0 and old == 1:
                key_f.append(t)
            elif name == "EVENT" and v == 1 and old == 0:
                evt_r.append(t)
            elif name == "STORE":
                if v == 1 and old == 0:
                    store_r.append(t)
                elif v == 0 and old == 1:
                    store_f.append(t)

    adc_dt = [(b - a) / 1e3 for a, b in zip(adc_r[:-1], adc_r[1:])]
    # Group KEY falling edges (ignore bounce edges within 15 ms of first falling edge)
    clean_key_f = []
    for kf in key_f:
        if not clean_key_f or (kf - clean_key_f[-1]) > 15_000_000:
            clean_key_f.append(kf)

    # Match each EVENT rising edge to most recent preceding clean KEY falling edge
    key_to_evt = []
    ki = 0
    for er in evt_r:
        while ki + 1 < len(clean_key_f) and clean_key_f[ki + 1] <= er:
            ki += 1
        if ki < len(clean_key_f) and clean_key_f[ki] <= er:
            dt_us = (er - clean_key_f[ki]) / 1e3
            if dt_us < 500_000:
                key_to_evt.append(dt_us)

    store_dur = []
    si = 0
    for sr in store_r:
        while si < len(store_f) and store_f[si] <= sr:
            si += 1
        if si < len(store_f):
            store_dur.append((store_f[si] - sr) / 1e3)

    return {
        "vcd_end_ms": round(t / 1e6, 3),
        "adc_n": len(adc_dt),
        "adc_min_us": round(min(adc_dt), 1) if adc_dt else 0,
        "adc_avg_us": round(statistics.mean(adc_dt), 1) if adc_dt else 0,
        "adc_max_us": round(max(adc_dt), 1) if adc_dt else 0,
        "adc_missed_gt25ms": sum(1 for d in adc_dt if d > 25000.0),
        "key_to_evt_n": len(key_to_evt),
        "key_to_evt_min_us": round(min(key_to_evt), 1) if key_to_evt else 0,
        "key_to_evt_avg_us": round(statistics.mean(key_to_evt), 1) if key_to_evt else 0,
        "key_to_evt_max_us": round(max(key_to_evt), 1) if key_to_evt else 0,
        "store_n": len(store_dur),
        "store_max_us": round(max(store_dur), 1) if store_dur else 0,
    }


if __name__ == "__main__":
    out = {}
    for arg in sys.argv[1:]:
        p = Path(arg)
        if p.suffix == ".vcd":
            out[p.name] = analyze_vcd(p)
        else:
            out[p.name] = parse_uart_log(p)
    print(json.dumps(out, indent=2))
