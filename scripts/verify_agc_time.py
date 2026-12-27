#!/usr/bin/env python3
"""Verify time-of-day, liftoff epoch, and Earth-orientation consistency across
the DSKY-matic / Apollo-Saturn-IB AGC simulation:

  1. Source config:
       - Apollo-Saturn-IB/src/cmc/SaturnStartupHelper.cpp  (SimClock origin UTC)
       - src/core/tmx_as205_config.h                       (T_L_prime_sec, LC-34 LLA)
  2. Pad load:
       - data/TM-X-62831_PAD_LOAD.txt                      (TEPHEM, AZO, LATITUDE, PADLONG)
  3. Saved-state snapshot (default: data/saved-state, or any path passed on CLI):
       - sim_clock section                                 (origin UTC + sim_elapsed_sec)
       - sat_bridge -> agc_t Erasable RAM                  (TIME2/TIME1, TEPHEM, AZO,
                                                            LATITUDE, PADLONG, MODREG,
                                                            and exact Colossus249 EARTHMX GMST)

Usage:
    python3 scripts/verify_agc_time.py [path/to/saved-state]
"""

import argparse
import datetime
import math
import os
import re
import struct
import sys

# Colossus 249 constants (PLANETARY_INERTIAL_ORIENTATION.agc)
EPHEMERIS_ORIGIN_UTC = datetime.datetime(1968, 7, 1, 0, 0, 0, tzinfo=datetime.timezone.utc)
WEARTH_REV_PER_CSEC = 0.973561855 / float(1 << 23)  # REVS/CSEC B+23
HISTORICAL_LIFTOFF_UTC = datetime.datetime(1968, 10, 11, 15, 2, 45, tzinfo=datetime.timezone.utc)
OLE_EPOCH_UTC = datetime.datetime(1899, 12, 30, 0, 0, 0, tzinfo=datetime.timezone.utc)


def agc_signed_15(word: int) -> int:
    """Decode 15-bit AGC ones'-complement integer to signed Python int."""
    w = word & 0o77777
    if w & 0o40000:
        return -((~w) & 0o37777)
    return w


def decode_dp_frac(hi: int, lo: int) -> float:
    """Decode AGC DP fraction (two 15-bit ones'-complement words, 28 mag bits)."""
    neg = bool(hi & 0o40000)
    h = (~hi if neg else hi) & 0o37777
    l = (~lo if neg else lo) & 0o37777
    val = ((h << 14) | l) / float(1 << 28)
    return -val if neg else val


def decode_tp_csec(w0: int, w1: int, w2: int) -> int:
    """Decode unsigned AGC triple-precision centiseconds (TEPHEM)."""
    return ((w0 & 0o37777) << 28) | ((w1 & 0o37777) << 14) | (w2 & 0o37777)


def decode_dp_csec(t2: int, t1: int) -> int:
    """Decode AGC TIME2/TIME1 double-precision centiseconds."""
    return ((t2 & 0o37777) << 14) | (t1 & 0o37777)


def gmst_deg_iau82(dt_utc: datetime.datetime) -> float:
    """Compute Greenwich Mean Sidereal Time [deg] for a UTC datetime."""
    y, m, d = dt_utc.year, dt_utc.month, dt_utc.day
    if m <= 2:
        y -= 1
        m += 12
    A = y // 100
    B = 2 - A + A // 4
    jd0 = math.floor(365.25 * (y + 4716)) + math.floor(30.6001 * (m + 1)) + d + B - 1524.5
    sec = dt_utc.second + dt_utc.microsecond / 1e6
    ut_days = (dt_utc.hour + dt_utc.minute / 60.0 + sec / 3600.0) / 24.0
    jd = jd0 + ut_days
    T = (jd - 2451545.0) / 36525.0
    return (
        280.46061837
        + 360.98564736629 * (jd - 2451545.0)
        + 0.000387933 * T * T
        - (T ** 3) / 38710000.0
    ) % 360.0


def fmt_hms(sec: float) -> str:
    sign = "-" if sec < 0 else "+"
    s = abs(sec)
    h = int(s // 3600)
    m = int((s // 60) % 60)
    r = s - 3600 * h - 60 * m
    return f"{sign}{h:02d}:{m:02d}:{r:05.2f}"


def parse_source_config(repo_root: str):
    helper_path = os.path.join(repo_root, "Apollo-Saturn-IB", "src", "cmc", "SaturnStartupHelper.cpp")
    cfg_path = os.path.join(repo_root, "src", "core", "tmx_as205_config.h")

    sim_start_utc = None
    with open(helper_path, "r", encoding="utf-8") as f:
        m = re.search(
            r"dtStart_utc\.SetDate\(\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*([0-9.]+)\s*\)",
            f.read(),
        )
        if m:
            y, mo, d, hh, mm, ss = (
                int(m.group(1)), int(m.group(2)), int(m.group(3)),
                int(m.group(4)), int(m.group(5)), float(m.group(6)),
            )
            sim_start_utc = datetime.datetime(
                y, mo, d, hh, mm, int(ss), int(round((ss % 1.0) * 1e6)),
                tzinfo=datetime.timezone.utc,
            )

    t_l_prime = None
    lat_cfg = lon_cfg = None
    with open(cfg_path, "r", encoding="utf-8") as f:
        txt = f.read()
        m = re.search(r"T_L_prime_sec\s*=\s*([0-9.+-]+)", txt)
        if m:
            t_l_prime = float(m.group(1))
        m_lat = re.search(r"CG_LLA_deg_m\[0\]\s*=\s*([0-9.+-]+)", txt)
        m_lon = re.search(r"CG_LLA_deg_m\[1\]\s*=\s*([0-9.+-]+)", txt)
        if m_lat and m_lon:
            lat_cfg, lon_cfg = float(m_lat.group(1)), float(m_lon.group(1))

    return sim_start_utc, t_l_prime, lat_cfg, lon_cfg


def parse_pad_load(pad_load_path: str):
    """Parse final octal word values written via V21N02E in TM-X-62831_PAD_LOAD.txt."""
    mem = {}
    pat = re.compile(r"^\s*([0-7]{5})E\s+([0-7]{5})E\s+E")
    with open(pad_load_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.split("#", 1)[0]
            m = pat.match(line)
            if m:
                mem[int(m.group(1), 8)] = int(m.group(2), 8)
    return mem


def inspect_saved_state(path: str):
    with open(path, "rb") as f:
        data = f.read()

    pos = 0
    magic = data[pos:pos + 8]; pos += 8
    if magic != b"DSKYMATC":
        raise ValueError(f"{path}: bad magic {magic!r}")
    fmt_ver, = struct.unpack_from("<I", data, pos); pos += 4
    ts_len, = struct.unpack_from("<I", data, pos); pos += 4
    iso_ts = data[pos:pos + ts_len].decode("utf-8", errors="replace"); pos += ts_len
    sim_elapsed, = struct.unpack_from("<d", data, pos); pos += 8
    nsec, = struct.unpack_from("<I", data, pos); pos += 4

    sections = {}
    for _ in range(nsec):
        nlen, = struct.unpack_from("<I", data, pos); pos += 4
        name = data[pos:pos + nlen].decode("utf-8", errors="replace"); pos += nlen
        slen, = struct.unpack_from("<Q", data, pos); pos += 8
        sections[name] = data[pos:pos + slen]; pos += slen

    sc = sections["sim_clock"]
    sc_ver, origin_ole, offset_sec, _, _, running = struct.unpack_from("<IddddB", sc, 0)
    origin_utc = OLE_EPOCH_UTC + datetime.timedelta(days=origin_ole)
    now_utc = origin_utc + datetime.timedelta(seconds=offset_sec)

    # Locate agc_t at the tail of sat_bridge using its fixed serialized size:
    #   u32 ver(4) + u64 CycleCounter(8) + Erasable(8*256*2=4096) + Fixed(40*1024*2=81920)
    #   + Parities(40*32*4=5120) + InputChannel(NUM_CHANNELS*2) + OutputChannel7(2)
    #   + OutputChannel10(32) + IndexValue(2) + InterruptRequests(1+NUM_INTERRUPT_TYPES)
    #   + flags(8)+WarningFilter(4)+DownruptTime(8)+Downlink(4)+NextZ(4)+ScalerCounter(4)
    #   + ChannelRoutineCount(4)+DskyTimer(4)+DskyFlash(4)+DskyChannel163(4)
    # In yaAGC: NUM_CHANNELS = 512 (1024 B), NUM_INTERRUPT_TYPES = 10 (11 B).
    sb = sections["sat_bridge"]
    tail_after_erasable = 81920 + 5120 + 1024 + 2 + 32 + 2 + 11 + 8 + 4 + 8 + 4 * 7
    eras_start = len(sb) - tail_after_erasable - 4096
    agc_ver, cycle_cnt = struct.unpack_from("<IQ", sb, eras_start - 12)
    if agc_ver != 1:
        raise ValueError(f"{path}: unexpected agc_t version {agc_ver} at computed offset {eras_start - 12}")

    def er(ecadr: int) -> int:
        bank = (ecadr >> 8) & 7
        off = ecadr & 0o377
        val, = struct.unpack_from("<h", sb, eras_start + (bank * 256 + off) * 2)
        return val & 0o77777

    return {
        "fmt_ver": fmt_ver,
        "saved_iso": iso_ts,
        "sim_elapsed": sim_elapsed,
        "sc_ver": sc_ver,
        "origin_utc": origin_utc,
        "offset_sec": offset_sec,
        "now_utc": now_utc,
        "running": bool(running),
        "cycle_cnt": cycle_cnt,
        "er": er,
    }


def main():
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser(description="Verify AGC time-of-day, liftoff epoch, and AZO/GMST.")
    ap.add_argument(
        "saved_state",
        nargs="?",
        default=os.path.join(repo_root, "data", "saved-state"),
        help="Path to saved-state file (default: data/saved-state)",
    )
    args = ap.parse_args()

    ok = True
    def check(cond: bool, msg: str):
        nonlocal ok
        status = "PASS" if cond else "FAIL"
        if not cond:
            ok = False
        print(f"  [{status}] {msg}")

    print("=== 1. Source Configuration ===")
    sim_start_utc, t_l_prime, lat_cfg, lon_cfg = parse_source_config(repo_root)
    liftoff_utc = sim_start_utc + datetime.timedelta(seconds=t_l_prime)
    print(f"  SimClock start (SaturnStartupHelper): {sim_start_utc.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]} UT")
    print(f"  T_L_prime_sec  (tmx_as205_config.h) : {t_l_prime:.3f} s")
    print(f"  Implied liftoff UTC                 : {liftoff_utc.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]} UT")
    check(
        abs((liftoff_utc - HISTORICAL_LIFTOFF_UTC).total_seconds()) < 1e-6,
        f"Liftoff UTC matches Apollo 7 historical liftoff ({HISTORICAL_LIFTOFF_UTC.strftime('%Y-%m-%d %H:%M:%S')} UT)",
    )

    print("\n=== 2. Pad Load (data/TM-X-62831_PAD_LOAD.txt) ===")
    pad = parse_pad_load(os.path.join(repo_root, "data", "TM-X-62831_PAD_LOAD.txt"))
    te_pad_cs = decode_tp_csec(pad[0o1706], pad[0o1707], pad[0o1710])
    te_pad_utc = EPHEMERIS_ORIGIN_UTC + datetime.timedelta(seconds=te_pad_cs / 100.0)
    azo_pad_rev = decode_dp_frac(pad[0o1711], pad[0o1712])
    az_pad_at_lo_deg = ((azo_pad_rev + WEARTH_REV_PER_CSEC * (te_pad_cs + t_l_prime * 100.0)) % 1.0) * 360.0
    true_gmst_lo_deg = gmst_deg_iau82(liftoff_utc)
    gmst_err_pad = (az_pad_at_lo_deg - true_gmst_lo_deg + 180.0) % 360.0 - 180.0

    print(f"  TEPHEM (01706..01710) = {pad[0o1706]:05o} {pad[0o1707]:05o} {pad[0o1710]:05o} -> {te_pad_utc.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]} UT")
    print(f"  AZO    (01711..01712) = {pad[0o1711]:05o} {pad[0o1712]:05o} -> {azo_pad_rev:.8f} rev ({azo_pad_rev * 360.0:.4f} deg @ 1968-07-01 00:00 UT)")
    print(f"  Colossus EARTHMX GMST @ liftoff = {az_pad_at_lo_deg:.4f} deg (IAU-82 true = {true_gmst_lo_deg:.4f} deg, diff = {gmst_err_pad:+.4f} deg)")
    check(abs((te_pad_utc - sim_start_utc).total_seconds()) < 0.01, "Pad-load TEPHEM matches SimClock start (0.00 s)")
    check(abs(gmst_err_pad) < 0.05, f"Colossus EARTHMX GMST at liftoff within 0.05 deg ({gmst_err_pad:+.4f} deg)")

    print(f"\n=== 3. Saved State ({args.saved_state}) ===")
    ss = inspect_saved_state(args.saved_state)
    er = ss["er"]
    t2, t1 = er(0o0024), er(0o0025)
    t_agc_cs = decode_dp_csec(t2, t1)
    te_cs = decode_tp_csec(er(0o1706), er(0o1707), er(0o1710))
    te_utc = EPHEMERIS_ORIGIN_UTC + datetime.timedelta(seconds=te_cs / 100.0)
    agc_now_utc = EPHEMERIS_ORIGIN_UTC + datetime.timedelta(seconds=(te_cs + t_agc_cs) / 100.0)
    azo_rev = decode_dp_frac(er(0o1711), er(0o1712))
    az_now_deg = ((azo_rev + WEARTH_REV_PER_CSEC * (te_cs + t_agc_cs)) % 1.0) * 360.0
    true_gmst_now_deg = gmst_deg_iau82(ss["now_utc"])
    gmst_err_now = (az_now_deg - true_gmst_now_deg + 180.0) % 360.0 - 180.0

    lat_deg = decode_dp_frac(er(0o2402), er(0o2403)) * 360.0
    lon_deg = ((decode_dp_frac(er(0o1263), er(0o1264)) * 360.0 + 180.0) % 360.0) - 180.0
    met_sec = ss["offset_sec"] - t_l_prime
    post_liftoff = abs((te_utc - liftoff_utc).total_seconds()) < 2.0
    clock_diff_ms = (agc_now_utc - ss["now_utc"]).total_seconds() * 1000.0

    print(f"  Saved timestamp (local)  : {ss['saved_iso']}  (sim_elapsed = {ss['sim_elapsed']:.3f} s)")
    print(f"  SimClock origin UTC      : {ss['origin_utc'].strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]} UT")
    print(f"  SimClock current UTC     : {ss['now_utc'].strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]} UT  (MET {fmt_hms(met_sec)})")
    print(f"  AGC TIME2/TIME1          : {t2:05o} {t1:05o} -> {t_agc_cs / 100.0:.2f} s ({fmt_hms(t_agc_cs / 100.0)[1:]})")
    print(f"  AGC TEPHEM (01706..01710): {er(0o1706):05o} {er(0o1707):05o} {er(0o1710):05o} -> {te_utc.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]} UT"
          f" ({'post-liftoff P11 epoch' if post_liftoff else 'pre-liftoff sim-start epoch'})")
    print(f"  AGC UTC (TEPHEM + TIME)  : {agc_now_utc.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]} UT  (vs SimClock: {clock_diff_ms:+.1f} ms)")
    print(f"  AGC AZO    (01711..01712): {er(0o1711):05o} {er(0o1712):05o} -> EARTHMX GMST = {az_now_deg:.4f} deg (true = {true_gmst_now_deg:.4f} deg, diff = {gmst_err_now:+.4f} deg)")
    print(f"  AGC PAD    (LAT / LONG)  : {lat_deg:+.6f} deg N, {lon_deg:+.6f} deg E  (cfg: {lat_cfg:+.6f}, {lon_cfg:+.6f})")

    check(abs((ss["origin_utc"] - sim_start_utc).total_seconds()) < 1e-3, "SimClock origin matches SaturnStartupHelper")
    check(abs(clock_diff_ms) < 50.0, f"AGC wall clock (TEPHEM + TIME2/TIME1) matches SimClock within 50 ms ({clock_diff_ms:+.1f} ms)")
    check(abs(gmst_err_now) < 0.05, f"AGC EARTHMX GMST matches true GMST within 0.05 deg ({gmst_err_now:+.4f} deg)")
    check(abs(lat_deg - lat_cfg) < 0.01 and abs(lon_deg - lon_cfg) < 0.01, "AGC LATITUDE / PADLONG match LC-34 config")

    print("\n" + ("ALL CHECKS PASSED." if ok else "ONE OR MORE CHECKS FAILED."))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
