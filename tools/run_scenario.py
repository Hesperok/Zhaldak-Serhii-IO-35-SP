#!/usr/bin/env python3
"""
LuxDose scenario runner over Wokwi RFC2217 serial bridge.
Works identically for Lab 3 (super loop), Lab 4 (FreeRTOS), and Lab 5 (QP/C).
"""
import argparse, json, os, re, sys, time
from pathlib import Path

sys.path.insert(0, "/tmp/lux.vn69ed/lib")
import serial


def open_port(port: int, timeout_s: float = 65.0):
    end = time.time() + timeout_s
    url = f"rfc2217://localhost:{port}?ign_set_control&timeout=3"
    while True:
        try:
            return serial.serial_for_url(url, 115200, timeout=0.2)
        except Exception:
            if time.time() > end:
                raise
            time.sleep(0.5)


def send_cmd(con, logf, cmd: str):
    con.write((cmd + "\r\n").encode())
    con.flush()
    logf.write(f"# HOST_TX t={time.time():.3f} {cmd}\n".encode())
    logf.flush()


def drain_for(con, logf, dur_s: float, lines_out: list, stop_on=None):
    end = time.time() + dur_s
    while time.time() < end:
        raw = con.readline()
        if raw:
            logf.write(raw)
            logf.flush()
            text = raw.decode(errors="replace").strip()
            if text:
                lines_out.append((time.time(), text))
                if stop_on and stop_on(text):
                    return True
    return False


def fatal_seen(lines):
    return any(("FATAL " in t or "Q_onError" in t) for _, t in lines)

def latest_hb_ms(lines):
    for _, t in reversed(lines):
        m = re.search(r"\bHB ms=(\d+)", t)
        if m:
            return int(m.group(1))
    return 0


def run_scenario(args):
    con = open_port(args.port)
    lines = []
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with con, open(out_path, "wb") as logf:
        # Wait for BOOT or first HB
        drain_for(con, logf, 6.0, lines, stop_on=lambda s: s.startswith("BOOT ") or s.startswith("HB "))
        drain_for(con, logf, 1.5, lines)

        sc = args.scenario
        if sc == "S1":
            send_cmd(con, logf, "RSTSTAT")
            drain_for(con, logf, 0.5, lines)
            target_ms = latest_hb_ms(lines) + args.duration * 1000
            wall_end = time.time() + max(90.0, args.duration * 2.5)
            while latest_hb_ms(lines) < target_ms and time.time() < wall_end and not fatal_seen(lines):
                drain_for(con, logf, 1.0, lines)
            for c in ("STATUS", "STATS", "MEM", "LAST", "TASKS", "STACK", "QSTAT"):
                send_cmd(con, logf, c)
                drain_for(con, logf, 0.6, lines)

        elif sc == "S3":
            send_cmd(con, logf, "RSTSTAT")
            drain_for(con, logf, 0.5, lines)
            start_hb = latest_hb_ms(lines)
            target_ms = start_hb + args.duration * 1000
            step = 0
            wall_end = time.time() + max(90.0, args.duration * 2.5)
            while latest_hb_ms(lines) < target_ms and time.time() < wall_end and not fatal_seen(lines):
                # Trigger long EXPORT and immediately send PING + STATUS + bad cmd during EXPORT
                send_cmd(con, logf, "EXPORT")
                time.sleep(0.03)
                send_cmd(con, logf, "PING")
                if step % 3 == 0:
                    send_cmd(con, logf, "STATUS")
                if step % 5 == 0:
                    send_cmd(con, logf, "BADCMD")
                step += 1
                drain_for(con, logf, 1.8, lines)
            for c in ("STATUS", "STATS", "MEM", "LAST", "TASKS", "STACK", "QSTAT"):
                send_cmd(con, logf, c)
                drain_for(con, logf, 0.7, lines)

        elif sc == "FAULT":
            send_cmd(con, logf, "RSTSTAT")
            send_cmd(con, logf, "OPEN")
            drain_for(con, logf, 4.5, lines)
            send_cmd(con, logf, "STATUS")
            drain_for(con, logf, 3.0, lines)
            send_cmd(con, logf, "STATUS")
            drain_for(con, logf, 5.0, lines)
            send_cmd(con, logf, "STATUS")
            send_cmd(con, logf, "CLOSE")
            drain_for(con, logf, 1.0, lines)
            for c in ("STATS", "LAST", "MEM"):
                send_cmd(con, logf, c)
                drain_for(con, logf, 0.6, lines)

        elif sc == "BOUNCE":
            send_cmd(con, logf, "RSTSTAT")
            target_ms = latest_hb_ms(lines) + 13500
            wall_end = time.time() + max(90.0, args.duration * 2.5)
            while latest_hb_ms(lines) < target_ms and time.time() < wall_end and not fatal_seen(lines):
                drain_for(con, logf, 0.8, lines)
            for c in ("STATUS", "STATS", "MEM"):
                send_cmd(con, logf, c)
                drain_for(con, logf, 0.6, lines)

        elif sc == "FLOOD":
            send_cmd(con, logf, "RSTSTAT")
            drain_for(con, logf, 0.4, lines)
            # Send EXPORT then immediate zero-pause burst of 32 PINGs (192 bytes > 128B ring)
            con.write(b"EXPORT\r\n" + b"PING\r\n" * 32)
            con.flush()
            logf.write(b"# HOST_TX FLOOD EXPORT + 32xPING\n")
            drain_for(con, logf, 3.0, lines)
            for c in ("STATS", "MEM", "PING"):
                send_cmd(con, logf, c)
                drain_for(con, logf, 0.6, lines)

        elif sc == "TORN":
            send_cmd(con, logf, "LAST")
            drain_for(con, logf, 0.8, lines)
            send_cmd(con, logf, "OPEN")
            drain_for(con, logf, 1.5, lines)
            send_cmd(con, logf, "CLOSE")
            drain_for(con, logf, 1.0, lines)
            send_cmd(con, logf, "LAST")
            drain_for(con, logf, 0.8, lines)

        elif sc == "BREAKPOINT":
            for interval_s in (2.0, 1.0, 0.5, 0.25):
                send_cmd(con, logf, "RSTSTAT")
                drain_for(con, logf, 0.4, lines)
                logf.write(f"# BREAKPOINT_STEP interval={interval_s}\n".encode())
                t_end = time.time() + 6.0
                while time.time() < t_end:
                    send_cmd(con, logf, "EXPORT")
                    time.sleep(0.03)
                    send_cmd(con, logf, "PING")
                    drain_for(con, logf, max(0.1, interval_s - 0.03), lines)
                send_cmd(con, logf, "STATS")
                drain_for(con, logf, 0.8, lines)

        elif sc in ("S2_REHEARSAL", "S2"):
            send_cmd(con, logf, "RSTSTAT")
            drain_for(con, logf, 0.5, lines)
            start_ms = latest_hb_ms(lines)
            target_dur_ms = args.duration * 1000
            boot_count = sum(1 for _, l in lines if l.startswith("BOOT "))
            last_query_ms = start_ms
            while True:
                drain_for(con, logf, 2.0, lines)
                cur_ms = latest_hb_ms(lines)
                if cur_ms - last_query_ms >= 60000:
                    last_query_ms = cur_ms
                    send_cmd(con, logf, "PING")
                    send_cmd(con, logf, "STATUS")
                if cur_ms - start_ms >= target_dur_ms:
                    break
            for c in ("STATUS", "STATS", "MEM", "LAST", "TASKS", "STACK", "QSTAT"):
                send_cmd(con, logf, c)
                drain_for(con, logf, 0.8, lines)
            end_ms = latest_hb_ms(lines)
            boot_count = sum(1 for _, l in lines if l.startswith("BOOT "))
            fatal_count = sum(1 for _, l in lines if "FATAL" in l or "Q_onError" in l)
            res = {
                "scenario": sc,
                "start_mcu_ms": start_ms,
                "end_mcu_ms": end_ms,
                "elapsed_mcu_ms": end_ms - start_ms,
                "target_mcu_ms": target_dur_ms,
                "boot_count": boot_count,
                "fatal_count": fatal_count,
                "valid": (end_ms - start_ms) >= target_dur_ms and boot_count <= 1 and fatal_count == 0,
                "log": str(out_path),
            }
            if args.result_json:
                Path(args.result_json).write_text(json.dumps(res, indent=2), encoding="utf-8")
            print(json.dumps(res, indent=2))

        elif sc == "CUSTOM":
            # Generic command sequence for Lab 4 / Lab 5 special experiments
            for cmd in args.commands.split(","):
                cmd = cmd.strip()
                if cmd:
                    send_cmd(con, logf, cmd)
                    drain_for(con, logf, 1.0, lines)
            drain_for(con, logf, args.duration, lines)
            for c in ("STATS", "MEM", "TASKS", "STACK", "QSTAT"):
                send_cmd(con, logf, c)
                drain_for(con, logf, 0.7, lines)

    print(f"Scenario {sc} finished: {len(lines)} lines, last HB={latest_hb_ms(lines)} ms")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario", choices=["S1", "S3", "FAULT", "BOUNCE", "FLOOD", "TORN", "BREAKPOINT", "S2_REHEARSAL", "S2", "CUSTOM"])
    ap.add_argument("--port", type=int, default=47235)
    ap.add_argument("--duration", type=int, default=45)
    ap.add_argument("--out", required=True)
    ap.add_argument("--result-json", default="")
    ap.add_argument("--commands", default="")
    run_scenario(ap.parse_args())
