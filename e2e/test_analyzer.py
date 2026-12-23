#!/usr/bin/env python3
"""
E2E tests for SDR++ Air Interface Analyzer (headless, e.g. under xvfb).

1. Fresh start: an almost empty config, so all edition defaults and config
   migrations run with every module loaded (themes, hidden menus and sources,
   start screen). The program must start and keep running.
2. TETRA chain with the bundled recording (File source): decoder, measurements,
   TX analysis, all four own windows open (tables, spectrum, network view are
   drawn), AFC on. Checks lock, MER, input rate and the TX analysis results,
   and that nothing crashes or blocks.
"""

import os
import shutil
import sys
import tempfile
import time
from e2e_common import (
    SDRPPTestContext, get_base_config, stats, STATS_MODE, http_get
)


def recording():
    here = os.path.dirname(os.path.abspath(__file__))
    return os.environ.get("E2E_TEST_FILE", os.path.join(here, "recordings", "tetra_synthetic.wav"))


def upsample_recording(src, dst, factor=8):
    """Write the 32 kS/s recording at factor x the rate (band-limited FFT
    interpolation). A real receiver delivers far more than 32 kS/s; at 32 kS/s
    neither the 25 kHz decoder VFO nor the 250 kHz TX analysis tap fit, so the
    VFO would be pushed to the band edge. Returns False if numpy is missing."""
    try:
        import numpy as np
        import wave
    except ImportError:
        return False
    with wave.open(src, "rb") as w:
        ch, sw, fs, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    if ch != 2 or sw != 2:
        return False
    a = np.frombuffer(raw, dtype="<i2").astype(np.float64).reshape(-1, 2)
    x = a[:, 0] + 1j * a[:, 1]
    X = np.fft.fftshift(np.fft.fft(x))
    m = len(x) * factor
    pad = (m - len(x)) // 2
    Y = np.concatenate([np.zeros(pad, complex), X, np.zeros(m - len(x) - pad, complex)])
    y = np.fft.ifft(np.fft.ifftshift(Y)) * factor
    out = np.empty((m, 2), dtype="<i2")
    out[:, 0] = np.clip(np.round(y.real), -32768, 32767)
    out[:, 1] = np.clip(np.round(y.imag), -32768, 32767)
    with wave.open(dst, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(fs * factor)
        w.writeframes(out.tobytes())
    return True


def log_has_crash(ctx):
    try:
        with open(ctx.log_path, "r", errors="replace") as f:
            txt = f.read()
    except Exception:
        return None
    for bad in ("Segmentation fault", "terminate called", "Aborted", "AddressSanitizer", "std::bad_alloc"):
        if bad in txt:
            return bad
    return None


def alive(ctx):
    return ctx.proc is not None and ctx.proc.poll() is None and "error" not in http_get(ctx.base_url, "/status")


def test_fresh_start():
    stats.test_start("test_fresh_start")
    base = get_base_config()
    cfg = {"modulesDirectory": base["modulesDirectory"], "resourcesDirectory": base["resourcesDirectory"]}
    with SDRPPTestContext() as ctx:
        ctx.write_configs(cfg)
        if not ctx.start():
            stats.test_fail("test_fresh_start", "SDR++ did not start with a fresh config")
            return False
        ctx.sleep(6.0)
        if not alive(ctx):
            stats.test_fail("test_fresh_start", "SDR++ stopped after start (fresh config)")
            return False
        crash = log_has_crash(ctx)
        if crash:
            stats.test_fail("test_fresh_start", f"log shows '{crash}'")
            return False
        # every SDR supported by the edition must load (SDRplay only where its
        # API library is installed, as on the build machine)
        try:
            with open(ctx.log_path, "r", errors="replace") as f:
                txt = f.read()
        except Exception:
            txt = ""
        bad = [l for l in txt.splitlines() if "Couldn't load" in l or "isn't a loadable module" in l or "Symbol resolution failed" in l]
        if bad:
            stats.test_fail("test_fresh_start", "module load error: " + bad[0][:200])
            return False
    stats.test_pass("test_fresh_start", "fresh config: defaults and migrations applied, all modules loaded, running")
    return True


def test_tetra_chain():
    stats.test_start("test_tetra_chain")
    src = recording()
    if not os.path.exists(src):
        stats.test_fail("test_tetra_chain", f"recording not found: {src}")
        return False
    # The file source takes the centre frequency from the file name; give the
    # recording one (the TETRA carrier is then at 438.2375 MHz = centre - 3 kHz)
    tmpdir = tempfile.mkdtemp(prefix="tetra_rec_")
    rec = os.path.join(tmpdir, "baseband_438240500Hz_12-00-00_01-01-2026.wav")
    upsampled = upsample_recording(src, rec)
    if not upsampled:
        shutil.copyfile(src, rec)
    stats.info(f"recording: {'upsampled to 256 kS/s' if upsampled else 'original 32 kS/s (numpy missing)'}")

    cfg = get_base_config()
    cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
    cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
    cfg["source"] = "File"
    cfg["File Source"] = {"path": rec, "filename": rec}
    cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
    cfg["theme"] = "RoSc light"

    with SDRPPTestContext() as ctx:
        ctx.write_configs(cfg)
        if not ctx.start():
            stats.test_fail("test_tetra_chain", "SDR++ did not start")
            return False
        ctx.sleep(1.0)
        ctx.module_cmd("File Source", "set_filename", rec)
        # the GUI opens the new path again on its next frame (file source menu);
        # starting from the HTTP thread at the same time races with it in the core
        ctx.sleep(1.5)
        http_get(ctx.base_url, "/sdr/start")
        # signal centre of the recording is about -3 kHz
        ctx.module_cmd("TETRA Analyzer", "set_offset", "-3000")
        ctx.module_cmd("TETRA Analyzer", "set_afc", "1")
        ctx.module_cmd("TETRA Analyzer", "set_txa", "1")
        ctx.module_cmd("TETRA Analyzer", "set_windows", "1")
        # burst analysis on the (continuous) downlink and a second carrier
        ctx.module_cmd("TETRA Analyzer", "set_bursts", "1")
        ctx.module_cmd("TETRA Analyzer", "set_multipath", "1")
        ctx.module_cmd("TETRA Analyzer", "set_alarm_test", "1")
        m0 = ctx.module_cmd("TETRA Analyzer", "get_measurements", timeout=8.0)
        if m0.get("center_hz"):
            ctx.module_cmd("TETRA Analyzer", "add_carrier", str(int(m0["center_hz"]) + 60000))

        best = None
        locked = False
        mp_quality_max = 0.0   # the looped recording restarts the slot fold at the wrap: use the best value seen
        t0 = time.time()
        while time.time() - t0 < 25.0:
            ctx.sleep(1.0)
            if not alive(ctx):
                stats.test_fail("test_tetra_chain", "SDR++ stopped while decoding")
                return False
            m = ctx.module_cmd("TETRA Analyzer", "get_measurements", timeout=8.0)
            if "error" in m:
                stats.test_fail("test_tetra_chain", f"module not responding: {m['error']}")
                return False
            best = m
            mp_quality_max = max(mp_quality_max, m.get("mp_quality", 0) or 0)
            if m.get("rx_state") == 2 and m.get("sync"):
                locked = True
            if locked and m.get("txa_valid") and m.get("input_rate", 0) > 0 and m.get("trend_points", 0) >= 6 \
                    and m.get("carriers_running", 0) >= 1 and m.get("aach_count", 0) > 0 and m.get("mp_slots", 0) >= 50 \
                    and m.get("alarms_total", 0) >= 1:
                break
        stats.info(f"last measurements: {best}")

        # layout presets: switching removes tile panels while the main window draws
        # (v0.23.3 crashed with bad_function_call going from a layout with the strip
        # below the waterfall to touch / classic)
        for lay in ("1", "3", "1", "0", "2", "3", "0"):
            ctx.module_cmd("TETRA Analyzer", "set_layout", lay)
            ctx.sleep(0.6)
            if not alive(ctx):
                stats.test_fail("test_tetra_chain", f"SDR++ stopped after switching to layout {lay}")
                return False

        # windows off again and analysis off: must not block either
        ctx.module_cmd("TETRA Analyzer", "set_windows", "0")
        ctx.module_cmd("TETRA Analyzer", "set_txa", "0")
        ctx.module_cmd("TETRA Analyzer", "set_bursts", "0")
        ctx.sleep(1.5)
        if not alive(ctx):
            stats.test_fail("test_tetra_chain", "SDR++ stopped after closing windows / analysis")
            return False
        crash = log_has_crash(ctx)
        if crash:
            stats.test_fail("test_tetra_chain", f"log shows '{crash}'")
            return False

        problems = []
        if not locked:
            problems.append("decoder never locked")
        if best and best.get("mer_db", 0) < 10:
            problems.append(f"MER low ({best.get('mer_db')})")
        if best and not best.get("txa_valid"):
            problems.append("TX analysis produced no result")
        if best and best.get("trend_points", 0) < 3:
            problems.append(f"trend history not filled ({best.get('trend_points')})")
        if best and best.get("carriers_running", 0) < 1:
            problems.append(f"second carrier not running ({best.get('carriers')} carriers)")
        if best and locked and best.get("aach_count", 0) <= 0:
            problems.append("no timeslot occupancy counted (AACH)")
        if best and not best.get("band_valid"):
            problems.append("band monitor (ADC peak / SNR) produced no value")
        elif best and not (-60.0 < best.get("band_peak_dbfs", -999) < 3.5):
            problems.append(f"band ADC peak implausible ({best.get('band_peak_dbfs')})")
        if best and best.get("sections", 0) != 13:
            problems.append(f"menu sections {best.get('sections')} (expected 13)")
        if best and best.get("burst_state", 0) < 1:
            problems.append(f"burst analysis not running ({best.get('burst_status')})")
        if best and locked and (best.get("mp_slots", 0) < 20 or mp_quality_max < 3.5):
            problems.append(f"multipath: training sequences not found in the real signal (slots {best.get('mp_slots')}, best quality {mp_quality_max})")
        if best:
            # modulation accuracy (TS 100 394-1 10.1.3): informative here, the
            # short looped recording may hold few CRC-checked bursts
            print(f"  modulation accuracy: grid {best.get('vem_grid')}, measured {best.get('vem_measured')}, "
                  f"rejected {best.get('vem_rejected')}, rms {best.get('vem_rms_pct')} %, peak {best.get('vem_peak_pct')} %, "
                  f"residual carrier {best.get('vem_c0_pct')} %")
        if best and best.get("alarms_total", 0) < 1:
            problems.append("test alarm was not raised")
        # report
        ctx.module_cmd("TETRA Analyzer", "make_report", "1")
        ctx.sleep(1.5)
        rp = ctx.module_cmd("TETRA Analyzer", "get_report", timeout=8.0).get("path", "")
        if not rp or rp.startswith("!") or not os.path.exists(rp):
            problems.append(f"report not written ({rp})")
        else:
            with open(rp, "r", errors="replace") as f:
                html = f.read()
            if "Summary" not in html or "<svg" not in html:
                problems.append("report incomplete")
            stats.info(f"report: {rp} ({len(html)} bytes)")
        if upsampled and best and best.get("txa_valid") and not (15000 < best.get("txa_obw_hz", 0) < 27000):
            problems.append(f"occupied bandwidth implausible ({best.get('txa_obw_hz')})")
        if problems:
            stats.test_fail("test_tetra_chain", "; ".join(problems))
            return False

    stats.test_pass("test_tetra_chain", "lock, MER, TX analysis, trends, carriers, bursts and own windows OK, no crash")
    return True


def make_burst_recording(path, fs=256000, seconds=6.0, ramp_sym=3.0, len_sym=231.0, noise_db=-55.0):
    """Synthetic uplink: 231-symbol bursts every 4 timeslots with cosine ramps
    of ramp_sym symbols, 8-PSK-like symbols, noise noise_db below full scale."""
    import numpy as np
    import wave
    n = int(fs * seconds)
    t_sym = np.arange(n) * 18000.0 / fs
    ph = np.mod(t_sym, 4 * 255.0) - 20.0
    env = np.zeros(n)
    up = (ph >= -ramp_sym / 2) & (ph < ramp_sym / 2)
    env[up] = 0.5 - 0.5 * np.cos(np.pi * (ph[up] + ramp_sym / 2) / ramp_sym)
    flat = (ph >= ramp_sym / 2) & (ph <= len_sym - ramp_sym / 2)
    env[flat] = 1.0
    dn = (ph > len_sym - ramp_sym / 2) & (ph < len_sym + ramp_sym / 2)
    env[dn] = 0.5 + 0.5 * np.cos(np.pi * (ph[dn] - (len_sym - ramp_sym / 2)) / ramp_sym)
    rng = np.random.default_rng(1)
    syms = np.exp(1j * np.pi / 4 * rng.integers(0, 8, int(t_sym[-1]) + 2))
    k = np.floor(t_sym).astype(int)
    f = t_sym - k
    sig = syms[k] * (1 - f) + syms[k + 1] * f
    namp = 10 ** (noise_db / 20) / np.sqrt(2)
    x = 0.3 * env * sig + namp * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    out = np.empty((n, 2), dtype="<i2")
    out[:, 0] = np.clip(np.round(x.real * 32767), -32768, 32767)
    out[:, 1] = np.clip(np.round(x.imag * 32767), -32768, 32767)
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(out.tobytes())


NTS1 = [1,1, 0,1, 0,0, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,1, 0,0]
NTS2 = [0,1, 1,1, 1,0, 1,0, 0,1, 0,0, 0,0, 1,1, 0,1, 1,1, 1,0]


def pi4_waveform(nsym, sps, rng, training=True):
    """pi/4-DQPSK with RRC (alpha 0.35); the centre of symbol k is at sample
    k*sps. With training=True every slot carries NTS1/NTS2 at symbols 122..132."""
    import numpy as np
    dph = {(0, 0): np.pi / 4, (0, 1): 3 * np.pi / 4, (1, 1): -3 * np.pi / 4, (1, 0): -np.pi / 4}
    bits = rng.integers(0, 2, (nsym, 2))
    if training:
        for s0 in range(0, nsym, 255):
            t = NTS1 if (s0 // 255) % 2 == 0 else NTS2
            for k in range(11):
                if s0 + 122 + k < nsym:
                    bits[s0 + 122 + k] = (t[2 * k], t[2 * k + 1])
    ph = np.cumsum([dph[(int(a), int(b))] for a, b in bits])
    sym = np.exp(1j * ph)
    span, a = 6, 0.35
    t = np.arange(-span * sps, span * sps + 1) / sps
    with np.errstate(divide="ignore", invalid="ignore"):
        h = (np.sin(np.pi * t * (1 - a)) + 4 * a * t * np.cos(np.pi * t * (1 + a))) / (np.pi * t * (1 - (4 * a * t) ** 2))
    h[span * sps] = 1 - a + 4 * a / np.pi
    sing = np.isclose(np.abs(t), 1 / (4 * a))
    h[sing] = a / np.sqrt(2) * ((1 + 2 / np.pi) * np.sin(np.pi / (4 * a)) + (1 - 2 / np.pi) * np.cos(np.pi / (4 * a)))
    up = np.zeros(nsym * sps, complex)
    up[::sps] = sym
    y = np.convolve(up, h)[span * sps: span * sps + nsym * sps]
    return y / np.sqrt(np.mean(np.abs(y) ** 2))


def make_two_freq_recording(path, fs=576000, seconds=5.0, off=100000.0, echo_us=111.1, echo_gain=0.5, ramp_sym=3.0):
    """Downlink (training sequences, one echo) at +off and uplink bursts at -off
    on the same slot grid: bursts start (-3 dB point about 0.4 symbol later)
    at symbol 20 of every 4th slot."""
    import numpy as np
    import wave
    sps = int(fs / 18000)
    # the file source loops: whole multiframes of 4 slots (1020 symbols) and a
    # whole number of carrier periods (100 kHz at 576 kS/s: 4.5 symbols), so
    # slot grid and phase continue seamlessly at the loop point
    nsym = max(1, int(seconds * 18000) // 3060) * 3060
    rng = np.random.default_rng(5)
    dl = pi4_waveform(nsym, sps, rng)
    d = int(round(echo_us * 1e-6 * fs))
    dl_e = dl.copy()
    dl_e[d:] += echo_gain * dl[:-d]
    ul = pi4_waveform(nsym, sps, rng, training=False)
    tsym = np.arange(nsym * sps) / sps
    ph = np.mod(tsym, 4 * 255.0) - 20.0
    env = np.zeros(len(tsym))
    up_ = (ph >= -ramp_sym / 2) & (ph < ramp_sym / 2)
    env[up_] = 0.5 - 0.5 * np.cos(np.pi * (ph[up_] + ramp_sym / 2) / ramp_sym)
    flat = (ph >= ramp_sym / 2) & (ph <= 231 - ramp_sym / 2)
    env[flat] = 1.0
    dn = (ph > 231 - ramp_sym / 2) & (ph < 231 + ramp_sym / 2)
    env[dn] = 0.5 + 0.5 * np.cos(np.pi * (ph[dn] - (231 - ramp_sym / 2)) / ramp_sym)
    n = np.arange(len(tsym))
    x = 0.2 * dl_e * np.exp(2j * np.pi * off * n / fs) + 0.2 * ul * env * np.exp(-2j * np.pi * off * n / fs)
    x += 10 ** (-70 / 20) / np.sqrt(2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    out = np.empty((len(x), 2), dtype="<i2")
    out[:, 0] = np.clip(np.round(x.real * 32767), -32768, 32767)
    out[:, 1] = np.clip(np.round(x.imag * 32767), -32768, 32767)
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(out.tobytes())


def test_timing_multipath():
    stats.test_start("test_timing_multipath")
    try:
        import numpy  # noqa: F401
    except ImportError:
        stats.test_pass("test_timing_multipath", "skipped (numpy missing)")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_tm_")
    rec = os.path.join(tmpdir, "baseband_430000000Hz_12-00-00_01-01-2026.wav")
    make_two_freq_recording(rec)
    cfg = get_base_config()
    cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
    cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
    cfg["source"] = "File"
    cfg["File Source"] = {"path": rec, "filename": rec}
    cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
    with SDRPPTestContext() as ctx:
        ctx.write_configs(cfg)
        if not ctx.start():
            stats.test_fail("test_timing_multipath", "SDR++ did not start")
            return False
        ctx.sleep(1.0)
        ctx.module_cmd("File Source", "set_filename", rec)
        # the GUI opens the new path again on its next frame (file source menu);
        # starting from the HTTP thread at the same time races with it in the core
        ctx.sleep(1.5)
        http_get(ctx.base_url, "/sdr/start")
        ctx.module_cmd("TETRA Analyzer", "set_afc", "0")
        ctx.module_cmd("TETRA Analyzer", "set_offset", "100000")
        ctx.module_cmd("TETRA Analyzer", "set_burst_freq", "429900000")
        ctx.module_cmd("TETRA Analyzer", "set_overload_check", "1")   # downlink tap on the TETRA VFO
        ctx.module_cmd("TETRA Analyzer", "set_multipath", "1")
        ctx.module_cmd("TETRA Analyzer", "set_windows", "1")
        best = None
        t0 = time.time()
        while time.time() - t0 < 30.0:
            ctx.sleep(1.0)
            if not alive(ctx):
                stats.test_fail("test_timing_multipath", "SDR++ stopped")
                return False
            m = ctx.module_cmd("TETRA Analyzer", "get_measurements", timeout=8.0)
            if "error" in m:
                stats.test_fail("test_timing_multipath", f"module not responding: {m['error']}")
                return False
            best = m
            if m.get("burst_n_full", 0) >= 20 and m.get("mp_slots", 0) >= 300 and m.get("burst_trans_n", 0) >= 10:
                break
        stats.info("timing/multipath: " + str({k: v for k, v in (best or {}).items() if k.startswith(("burst", "mp_"))}))
        crash = log_has_crash(ctx)
        if crash:
            stats.test_fail("test_timing_multipath", f"log shows '{crash}'")
            return False
        b = best or {}
        problems = []
        if b.get("burst_n_full", 0) < 20:
            problems.append(f"too few bursts ({b.get('burst_n_full')}, {b.get('burst_status')})")
        # overload check: the generated downlink is constant, so it must not drop during the bursts
        if b.get("burst_desense_n", 0) < 3:
            problems.append(f"overload check: no result ({b.get('burst_desense_n')} bursts)")
        elif abs(b.get("burst_desense_db", 99)) > 1.0:
            problems.append(f"overload check: downlink changes {b.get('burst_desense_db')} dB during the bursts (generated: 0)")
        if b.get("burst_trans_n", 0) < 5:
            problems.append("no ramp spectrum")
        if b.get("burst_gap_dbfs", -999) < -150 or b.get("burst_gap_dbfs", -999) > -30:
            problems.append(f"uplink noise implausible ({b.get('burst_gap_dbfs')})")
        if not b.get("mp_valid"):
            problems.append(f"multipath: no result ({b.get('mp_slots')} slots, quality {b.get('mp_quality')})")
        else:
            if not (90.0 < b.get("mp_echo_us", -999) < 135.0):
                problems.append(f"echo delay {b.get('mp_echo_us')} us (generated 111 us)")
            if not (-9.5 < b.get("mp_echo_db", -999) < -3.0):
                problems.append(f"echo level {b.get('mp_echo_db')} dB (generated -6 dB)")
        if problems:
            stats.test_fail("test_timing_multipath", "; ".join(problems))
            return False
    stats.test_pass("test_timing_multipath", "bursts, overload check, ramp spectrum, uplink noise and echo as generated")
    return True


def test_bursts():
    stats.test_start("test_bursts")
    try:
        import numpy  # noqa: F401
    except ImportError:
        stats.test_pass("test_bursts", "skipped (numpy missing)")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_burst_")
    rec = os.path.join(tmpdir, "baseband_430000000Hz_12-00-00_01-01-2026.wav")
    make_burst_recording(rec)
    cfg = get_base_config()
    cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
    cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
    cfg["source"] = "File"
    cfg["File Source"] = {"path": rec, "filename": rec}
    cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
    with SDRPPTestContext() as ctx:
        ctx.write_configs(cfg)
        if not ctx.start():
            stats.test_fail("test_bursts", "SDR++ did not start")
            return False
        ctx.sleep(1.0)
        ctx.module_cmd("File Source", "set_filename", rec)
        # the GUI opens the new path again on its next frame (file source menu);
        # starting from the HTTP thread at the same time races with it in the core
        ctx.sleep(1.5)
        http_get(ctx.base_url, "/sdr/start")
        ctx.module_cmd("TETRA Analyzer", "set_offset", "0")
        ctx.module_cmd("TETRA Analyzer", "set_bursts", "1")
        ctx.module_cmd("TETRA Analyzer", "set_windows", "1")
        best = None
        t0 = time.time()
        while time.time() - t0 < 25.0:
            ctx.sleep(1.0)
            if not alive(ctx):
                stats.test_fail("test_bursts", "SDR++ stopped during the burst analysis")
                return False
            m = ctx.module_cmd("TETRA Analyzer", "get_measurements", timeout=8.0)
            if "error" in m:
                stats.test_fail("test_bursts", f"module not responding: {m['error']}")
                return False
            best = m
            if m.get("burst_n_full", 0) >= 25 and m.get("burst_len_sym", -999) > 0:
                break
        stats.info("burst results: " + str({k: v for k, v in (best or {}).items() if k.startswith("burst")}))
        crash = log_has_crash(ctx)
        if crash:
            stats.test_fail("test_bursts", f"log shows '{crash}'")
            return False
        problems = []
        if not best or best.get("burst_n_full", 0) < 10:
            problems.append(f"too few bursts detected ({best.get('burst_n_full') if best else None}, {best.get('burst_status') if best else ''})")
        else:
            if not (222.0 < best.get("burst_len_sym", 0) < 240.0):
                problems.append(f"burst length {best.get('burst_len_sym')} sym (nominal 231)")
            if not (0.0 < best.get("burst_rise_sym", -999) < 8.0):
                problems.append(f"ramp-up {best.get('burst_rise_sym')} sym (3 sym ramp)")
            if not (0.0 < best.get("burst_fall_sym", -999) < 8.0):
                problems.append(f"ramp-down {best.get('burst_fall_sym')} sym (3 sym ramp)")
            if not (best.get("burst_ripple_pos_db", 99) < 1.5 and best.get("burst_ripple_neg_db", -99) > -1.5):
                problems.append(f"ripple {best.get('burst_ripple_pos_db')}/{best.get('burst_ripple_neg_db')} dB")
        if problems:
            stats.test_fail("test_bursts", "; ".join(problems))
            return False
    stats.test_pass("test_bursts", "synthetic bursts: count, length, ramps and ripple as generated")
    return True


def test_layout_stability():
    """The menu must not move while the window width stays the same (values that
    change, SYSINFO fields that come only in some broadcasts), at a normal and at
    the minimum menu width. Measured on the screen: row profile of the menu."""
    stats.test_start("test_layout_stability")
    try:
        import numpy  # noqa: F401
        from xgrab import Grabber, moved_rows
        grab = Grabber()
    except Exception as e:  # noqa: BLE001
        stats.test_pass("test_layout_stability", f"skipped ({e})")
        return True
    problems = []
    for menu_w in (420, 300):
        tmpdir = tempfile.mkdtemp(prefix="tetra_layout_")
        rec = os.path.join(tmpdir, "baseband_438240500Hz_12-00-00_01-01-2026.wav")
        if not upsample_recording(recording(), rec):
            shutil.copyfile(recording(), rec)
        cfg = get_base_config()
        cfg["moduleInstances"].pop("Radio", None)
        cfg["streams"].pop("Radio", None)
        cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
        cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
        cfg["source"] = "File"
        cfg["File Source"] = {"path": rec, "filename": rec}
        cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
        # tall enough that "Network & cell" with all its lines is on the screen
        # (the CI display is 1600x1400 for this)
        scr_h = int(os.environ.get("E2E_SCREEN_H", "1400"))
        cfg["windowSize"] = {"w": 1600, "h": scr_h}
        cfg["menuWidth"] = menu_w
        with SDRPPTestContext() as ctx:
            ctx.write_configs(cfg)
            if not ctx.start():
                stats.test_fail("test_layout_stability", "SDR++ did not start")
                return False
            ctx.sleep(2.0)
            ctx.module_cmd("File Source", "set_filename", rec)
            # the GUI opens the new path again on its next frame (file source menu);
            # starting from the HTTP thread at the same time races with it in the core
            ctx.sleep(1.5)
            http_get(ctx.base_url, "/sdr/start")
            ctx.module_cmd("TETRA Analyzer", "set_offset", "-3000")
            # the classic layout (menu with tiles) is no longer offered in the GUI and is
            # ignored in the config; this test still measures it until its code is removed
            ctx.module_cmd("TETRA Analyzer", "inst", "ui 0")
            ctx.module_cmd("TETRA Analyzer", "set_layout", "1")   # tiles: Network & cell stays in the menu
            locked = False
            t0 = time.time()
            while time.time() - t0 < 30.0:
                ctx.sleep(1.0)
                m = ctx.module_cmd("TETRA Analyzer", "get_measurements", timeout=8.0)
                if m.get("rx_state") == 2 and m.get("sync"):
                    locked = True
                    break
            if not locked:
                problems.append(f"menu {menu_w}: decoder did not lock")
                continue
            ctx.sleep(4.0)   # several SYSINFO rotations, all lines seen once
            # the label column of the menu (static texts only; status boxes left
            # of it and values right of it are excluded): any change = movement
            # (down to the bottom: the lines with values that come and go are there)
            region = (36, 120, 74, scr_h - 130)
            ref = grab.gray(*region)
            rows = []
            prev_locked = True
            for _ in range(50):   # 10 s
                ctx.sleep(0.2)
                img = grab.gray(*region)
                m = ctx.module_cmd("TETRA Analyzer", "get_measurements", timeout=8.0)
                now_locked = m.get("rx_state") == 2
                # the looped recording loses the lock at the wrap ("Decoder: Unlocked"):
                # a real content change, not a movement - skip those grabs
                if now_locked and prev_locked:
                    rows.append(moved_rows(ref, img))
                prev_locked = now_locked
            # one line may change its text (lock state at the wrap of the looped
            # recording); a moved layout changes a whole block of lines
            moved = [r for r in rows if r > 40]
            stats.info(f"menu {menu_w}: changed label rows per grab {rows}")
            if moved:
                problems.append(f"menu {menu_w}: layout moved in {len(moved)} of {len(rows)} grabs (up to {max(moved)} rows)")
            if not alive(ctx):
                problems.append(f"menu {menu_w}: SDR++ stopped")
    if problems:
        stats.test_fail("test_layout_stability", "; ".join(problems))
        return False
    stats.test_pass("test_layout_stability", "menu does not move at a constant width (420 px and 300 px)")
    return True


def test_instrument_ui():
    """Instrument UI (test version): every mode and view in both languages is
    drawn with a running cell (status bar, message line, own main view instead
    of the waterfall, softkeys); the program must keep running and stay locked."""
    stats.test_start("test_instrument_ui")
    tmpdir = tempfile.mkdtemp(prefix="tetra_inst_")
    rec = os.path.join(tmpdir, "baseband_438240500Hz_12-00-00_01-01-2026.wav")
    if not upsample_recording(recording(), rec):
        shutil.copyfile(recording(), rec)
    cfg = get_base_config()
    cfg["moduleInstances"].pop("Radio", None)
    cfg["streams"].pop("Radio", None)
    cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
    cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
    cfg["source"] = "File"
    cfg["File Source"] = {"path": rec, "filename": rec}
    cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
    cfg["showMenu"] = False
    cfg["TETRA Analyzer"] = {"instUi": True, "hamMode": True}
    with SDRPPTestContext() as ctx:
        ctx.write_configs(cfg)
        if not ctx.start():
            stats.test_fail("test_instrument_ui", "SDR++ did not start")
            return False
        ctx.sleep(2.0)
        ctx.module_cmd("File Source", "set_filename", rec)
        # the GUI opens the new path again on its next frame (file source menu);
        # starting from the HTTP thread at the same time races with it in the core
        ctx.sleep(1.5)
        http_get(ctx.base_url, "/sdr/start")
        ctx.module_cmd("TETRA Analyzer", "set_offset", "-3000")
        ctx.sleep(6.0)
        for lang in ("en", "de"):
            ctx.module_cmd("TETRA Analyzer", "inst", "lang " + lang)
            for mode in range(4):
                ctx.module_cmd("TETRA Analyzer", "inst", "mode %d" % mode)
                ctx.sleep(1.0)
            ctx.module_cmd("TETRA Analyzer", "inst", "mode 1")
            for view in range(7):
                ctx.module_cmd("TETRA Analyzer", "inst", "view %d" % view)
                ctx.sleep(1.0)
        # with a module view in place of the waterfall the per-frame work must keep
        # running (the core does not emit onWaterfallDrawn then), and leaving the
        # view must bring the waterfall back
        def st():
            return ctx.module_cmd("TETRA Analyzer", "inst", "state") or {}
        ctx.module_cmd("TETRA Analyzer", "inst", "mode 1")
        ctx.module_cmd("TETRA Analyzer", "inst", "view 1")
        ctx.sleep(1.0)
        f0 = st().get("frames", 0)
        ctx.sleep(1.5)
        s1 = st()
        if s1.get("main", -1) < 0 or s1.get("frames", 0) <= f0:
            stats.test_fail("test_instrument_ui", f"per-frame work stops with a module view: {f0} -> {s1}")
            return False
        ctx.module_cmd("TETRA Analyzer", "inst", "view 5")
        ctx.sleep(1.0)
        if st().get("bottom", True):
            stats.test_fail("test_instrument_ui", "Measure shows a strip below the main view")
            return False
        ctx.module_cmd("TETRA Analyzer", "inst", "view 0")
        ctx.sleep(1.0)
        s2 = st()
        ctx.module_cmd("TETRA Analyzer", "inst", "mode 2")
        ctx.sleep(1.0)
        ctx.module_cmd("TETRA Analyzer", "inst", "mode 0")
        ctx.sleep(1.0)
        s3 = st()
        # strip below the main view only in Monitor
        if s2.get("main") != -1 or s3.get("main") != -1 or s2.get("bottom") or not s3.get("bottom"):
            stats.test_fail("test_instrument_ui", f"waterfall not back after a module view: spectrum {s2}, monitor {s3}")
            return False
        # all settings pages (the former SDR menu sections are drawn there) and the
        # RF / Gain window; no SDR menu while the instrument UI is active
        if not st().get("menuDisabled"):
            stats.test_fail("test_instrument_ui", "SDR menu still available in the instrument UI")
            return False
        for page in range(21):
            ctx.module_cmd("TETRA Analyzer", "inst", "settings %d" % page)
            ctx.sleep(0.6)
        ctx.module_cmd("TETRA Analyzer", "inst", "settings -1")
        ctx.module_cmd("TETRA Analyzer", "inst", "rf 1")
        ctx.sleep(1.0)
        ctx.module_cmd("TETRA Analyzer", "inst", "rf 0")
        # drive test map: a drive loaded from a CSV log is drawn
        csv = os.path.join(tmpdir, "drive.csv")
        with open(csv, "w") as f:
            f.write("time;level_dbfs;mer_db;rx_state;ber;mcc;mnc;cc;dl_freq_hz;gps_fix;lat;lon\n")
            for i in range(50):
                f.write(f"2026-07-01T12:00:{i:02d}+02:00;{-50 - i};{25 - i * 0.3:.1f};2;1e-4;901;9999;1;438237500;1;{51.3 + i * 0.0004:.6f};{9.45 + i * 0.0002:.6f}\n")
        ctx.module_cmd("TETRA Analyzer", "inst", "mode 2")
        ctx.module_cmd("TETRA Analyzer", "inst", "drive " + csv)
        ctx.module_cmd("TETRA Analyzer", "inst", "site 51.31 9.46")
        ctx.sleep(1.5)
        if st().get("drivePoints") != 50:
            stats.test_fail("test_instrument_ui", f"drive map: {st().get('drivePoints')} points shown, expected 50")
            return False
        # map tiles under the drive map: a test provider with local tiles (file://),
        # so that no real map service is used by the tests
        import zlib, struct, math
        def png(path, rgb):
            raw = b"".join(b"\x00" + bytes(rgb) * 256 for _ in range(256))
            def chunk(t, d):
                return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
            with open(path, "wb") as f:
                f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 256, 256, 8, 2, 0, 0, 0)) +
                        chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))
        tdir = os.path.join(tmpdir, "tiles")
        for z in range(8, 18):
            n = 2 ** z
            r0, r1 = math.radians(51.33), math.radians(51.29)
            xa, xb = int((9.43 + 180) / 360 * n), int((9.48 + 180) / 360 * n)
            ya = int((1 - math.log(math.tan(r0) + 1 / math.cos(r0)) / math.pi) / 2 * n)
            yb = int((1 - math.log(math.tan(r1) + 1 / math.cos(r1)) / math.pi) / 2 * n)
            for x in range(xa, xb + 1):
                for y in range(ya, yb + 1):
                    os.makedirs(os.path.join(tdir, str(z), str(x)), exist_ok=True)
                    png(os.path.join(tdir, str(z), str(x), f"{y}.png"), ((x * 40) % 200 + 40, (y * 70) % 200 + 40, 150))
        ctx.module_cmd("TETRA Analyzer", "inst", "tiles file://" + tdir + "/{z}/{x}/{y}.png")
        tex = 0
        for _ in range(20):
            ctx.sleep(0.5)
            tex = st().get("mapTextures", 0)
            if tex > 0:
                break
        if tex <= 0:
            stats.test_fail("test_instrument_ui", "drive map: no map tiles loaded from the test provider")
            return False
        # saved map from the test provider: created, listed and shown offline
        ctx.module_cmd("TETRA Analyzer", "inst", "savemap testmap 51.31 9.455 1.0 16")
        res = {}
        for _ in range(60):
            ctx.sleep(0.5)
            res = ctx.module_cmd("TETRA Analyzer", "inst", "savemap") or {}
            if not res.get("busy"):
                break
        ctx.module_cmd("TETRA Analyzer", "inst", "tiles refresh")
        ctx.sleep(0.5)
        ctx.module_cmd("TETRA Analyzer", "inst", "tiles saved:testmap")
        tex = 0
        for _ in range(20):
            ctx.sleep(0.5)
            tex = st().get("mapTextures", 0)
            if tex > 0:
                break
        # map image with the saved map underneath
        ctx.module_cmd("TETRA Analyzer", "inst", "mapimg save")
        img = {}
        for _ in range(60):
            ctx.sleep(0.5)
            img = ctx.module_cmd("TETRA Analyzer", "inst", "mapimg") or {}
            if not img.get("busy") and img.get("status"):
                break
        ipath = str(img.get("status", ""))[6:]
        if not (str(img.get("status", "")).startswith("Saved ") and os.path.exists(ipath) and open(ipath, "rb").read(4) == b"\x89PNG"):
            stats.test_fail("test_instrument_ui", f"map image: {img}")
            return False
        ctx.module_cmd("TETRA Analyzer", "inst", "tiles off")
        if res.get("status") != "saved" or tex <= 0:
            stats.test_fail("test_instrument_ui", f"saved map: {res}, {tex} tiles shown")
            return False
        ctx.module_cmd("TETRA Analyzer", "inst", "mode 1")
        # switch to the classic layout and back (panels are removed and registered again)
        ctx.module_cmd("TETRA Analyzer", "inst", "ui 0")
        ctx.sleep(1.0)
        if st().get("menuDisabled"):
            stats.test_fail("test_instrument_ui", "SDR menu not back in the classic layout")
            return False
        ctx.module_cmd("TETRA Analyzer", "inst", "ui 1")
        ctx.sleep(1.0)
        if not alive(ctx):
            stats.test_fail("test_instrument_ui", "SDR++ stopped while switching modes/views")
            return False
        # the decoder must be (or get again) locked; the views started analyses
        # (more load), so allow a few seconds for a re-lock (e.g. at the file wrap)
        m = None
        for _ in range(8):
            m = ctx.module_cmd("TETRA Analyzer", "get_measurements", timeout=8.0)
            if m and m.get("rx_state") == 2:
                break
            ctx.sleep(1.0)
        if not m or m.get("rx_state") != 2:
            stats.test_fail("test_instrument_ui", f"decoder not locked after the UI run: {m}")
            return False
    stats.test_pass("test_instrument_ui", "4 modes, 7 views, EN/DE, frame work with module view, waterfall back, 17 settings pages, RF window, drive map with tiles, saved map and map image, no SDR menu, classic and back")
    return True


def test_listen_mute():
    """"Mute encrypted" (GitHub issue #1): the per-timeslot encryption state
    must stay encrypted for a long call with several transmissions (no new
    channel allocation after 60 s) and must be "unknown" (muted) for a call
    whose setup was not received. The recording has no traffic channels, so
    the state machine (subscribers.h, used by the listen loop) is compiled
    and run on its own with the PDU sequences of these cases."""
    stats.test_start("test_listen_mute")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_listen_mute", f"skipped (no C++ compiler '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_mute_")
    exe = os.path.join(tmpdir, "test_listen_mute")
    r = subprocess.run([cxx, "-std=c++17", "-I" + d, "-I" + os.path.join(d, "decoder", "src"),
                        os.path.join(here, "gen", "test_listen_mute.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_listen_mute", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=30)
    stats.info(r.stdout.strip())
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_listen_mute", "; ".join(bad) or "failed")
        return False
    stats.test_pass("test_listen_mute", "long encrypted call stays muted, unknown call muted, release/late entry handled")
    return True


def test_voice_recorder():
    """Audio recording with the drive (voice_recorder.h): one WAV file per
    drive with the speech bit-exact, pauses shortened to 0.5 s, lost bursts
    filled with their real length, calls / transmissions / GSSI filter in
    <log>_audio.csv. The recording has no traffic channels, so the recorder
    is compiled and run on its own with speech slots in TDMA order."""
    stats.test_start("test_voice_recorder")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_voice_recorder", f"skipped (no C++ compiler '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_voice_")
    exe = os.path.join(tmpdir, "test_voice_recorder")
    r = subprocess.run([cxx, "-std=c++17", "-pthread", "-I" + d,
                        os.path.join(here, "gen", "test_voice_recorder.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_voice_recorder", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe, tmpdir], capture_output=True, text=True, timeout=60)
    stats.info(r.stdout.strip())
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_voice_recorder", "; ".join(bad) or "failed")
        return False
    stats.test_pass("test_voice_recorder", "one WAV per drive, speech bit-exact, pauses 0.5 s, calls, transmissions and GSSI filter correct")
    return True


def test_clock_cal():
    """Calibration of the SDR's internal clock against its reference
    (clock_cal.h, requested by the USRP source): simulated source and carrier
    measurement - result, abort on lock loss / no relock / cancel, always back
    on the reference."""
    stats.test_start("test_clock_cal")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_clock_cal", f"skipped (no C++ compiler '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_clkcal_")
    exe = os.path.join(tmpdir, "test_clock_cal")
    r = subprocess.run([cxx, "-std=c++17", "-DTETRA_CLOCK_CAL_STANDALONE", "-I" + os.path.join(root, "core", "src"), "-I" + d,
                        os.path.join(here, "gen", "test_clock_cal.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_clock_cal", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=30)
    stats.info(r.stdout.strip())
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_clock_cal", "; ".join(bad) or "failed")
        return False
    stats.test_pass("test_clock_cal", "internal clock error found, aborts cleanly, always back on the reference")
    return True


def test_ul_vem():
    """Modulation accuracy and frequency error of uplink bursts (etsi_ul_vem.h,
    burst_dsp.h; TS 100 394-1 10.1.3 / 10.2.1): synthetic normal and control
    uplink bursts with known vector error, residual carrier, frequency error,
    droop, noise and inverted spectrum - burst type, timing, ideal symbols
    (CRC-checked or decided) and the measured values."""
    stats.test_start("test_ul_vem")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    dec = os.path.join(d, "decoder", "src")
    cxx = os.environ.get("CXX", "g++")
    cc = os.environ.get("CC", "gcc")
    if shutil.which(cxx) is None or shutil.which(cc) is None:
        stats.test_pass("test_ul_vem", f"skipped (no compilers '{cc}' / '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_ulvem_")
    objs = []
    for name in ["tetra_scramb", "tetra_interleave", "tetra_conv_enc", "crc_simple", "tetra_rm3014", "viterbi", "viterbi_cch", "osmo_conv"]:
        o = os.path.join(tmpdir, name + ".o")
        r = subprocess.run([cc, "-c", "-O2", "-I" + dec, os.path.join(dec, "lower_mac", name + ".c"), "-o", o],
                           capture_output=True, text=True)
        if r.returncode != 0:
            stats.test_fail("test_ul_vem", "compile error (" + name + "): " + r.stderr[-400:])
            return False
        objs.append(o)
    exe = os.path.join(tmpdir, "test_ul_vem")
    r = subprocess.run([cxx, "-O2", "-std=c++17", "-I" + d, "-I" + dec,
                        os.path.join(here, "gen", "test_ul_vem.cpp")] + objs + ["-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_ul_vem", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
    stats.info("\n".join(l for l in r.stdout.splitlines() if not l.startswith("ok:")))
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_ul_vem", "; ".join(bad[:10]) or "failed")
        return False
    stats.test_pass("test_ul_vem", "burst type, timing and ideal symbols found; vector error, residual carrier and frequency as put in")
    return True


def test_dmo():
    """TETRA direct mode receiver (dmo_rx.h, dmo_mac.h; EN 300 396-2/-3):
    synthetic DM channel with DSB and DNB (call set-up, speech, stealing,
    DM-TX CEASED, DM-RELEASE, fragmented DM-SDS, end-to-end encrypted call)
    and a TMO burst - burst types, timing, carrier offset, CRCs, messages,
    speech bits for the codec and SDS text; transmitter measurements
    (dmo_vem.h, dmo_mask.h): vector error, frequency, SNR, time mask, adjacent
    power and switching transients on bursts with known faults."""
    stats.test_start("test_dmo")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    dec = os.path.join(d, "decoder", "src")
    cxx = os.environ.get("CXX", "g++")
    cc = os.environ.get("CC", "gcc")
    if shutil.which(cxx) is None or shutil.which(cc) is None:
        stats.test_pass("test_dmo", f"skipped (no compilers '{cc}' / '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_dmo_")
    objs = []
    for name in ["tetra_scramb", "tetra_interleave", "tetra_conv_enc", "crc_simple", "tetra_rm3014", "viterbi", "viterbi_cch", "osmo_conv"]:
        o = os.path.join(tmpdir, name + ".o")
        r = subprocess.run([cc, "-c", "-O2", "-I" + dec, os.path.join(dec, "lower_mac", name + ".c"), "-o", o],
                           capture_output=True, text=True)
        if r.returncode != 0:
            stats.test_fail("test_dmo", "compile error (" + name + "): " + r.stderr[-400:])
            return False
        objs.append(o)
    exe = os.path.join(tmpdir, "test_dmo")
    r = subprocess.run([cxx, "-O2", "-std=c++17", "-I" + d, "-I" + dec,
                        os.path.join(here, "gen", "test_dmo.cpp")] + objs + ["-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_dmo", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
    stats.info("\n".join(l for l in r.stdout.splitlines() if not l.startswith("ok:")))
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_dmo", "; ".join(bad[:10]) or "failed")
        return False
    stats.test_pass("test_dmo", "DM bursts, messages, speech bits and SDS text as sent; TMO burst rejected; vector error, frequency, SNR, time mask, ACP, transients and slave synchronisation as generated")
    return True


def test_m17():
    """M17 receiver (m17_phy.h, m17_rx.h, m17_link.h; M17 Protocol Specification
    2.2.0): CRC test vectors, Golay generator, interleaver and address encoding
    from the specification, then a synthetic 4FSK channel with voice + META text,
    AES encrypted voice (not played), voice+data at 1600 bit/s with lost frames,
    a late join from the LICH, carrier offset and noise; transmitter measurements
    (deviation, carrier, symbol rate, FSK error, 1.3 / 1.5), BERT mode with PRBS9
    (2.10, Appendix G), the 1.2 kHz calibration tone (1.3), packet mode with
    SMS and APRS (2.9, 3.3.2), preamble (1.4.1), end marker (1.4.5), transmit
    filter response (1.3), course over the transmission and adjacent channel
    power / transients against EN 300 113 (reference)."""
    stats.test_start("test_m17")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_m17", f"skipped (no compiler '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_m17_")
    exe = os.path.join(tmpdir, "test_m17")
    r = subprocess.run([cxx, "-O2", "-std=c++17", "-I" + d, os.path.join(here, "gen", "test_m17.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_m17", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
    stats.info("\n".join(l for l in r.stdout.splitlines() if not l.startswith("ok:")))
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_m17", "; ".join(bad[:10]) or "failed")
        return False
    stats.test_pass("test_m17", "coding as specified; transmissions, LSF, META text, speech payloads, encryption and Codec 2 rate rules, lost frames and late join as sent; deviation, carrier, symbol rate, BERT and calibration tone measured; SMS and APRS packets as sent; preamble, end marker, transmit filter, course, adjacent channel power and transients")
    return True


def test_fm():
    """FM transmitter measurements (fm_meas.h; EN 300 086, TS 103 236): DCS code
    words and code table, limits, then a synthetic FM channel: carrier in pauses,
    peak deviation, test tone with distortion and SINAD, adjacent channel power
    against the Bessel series, all CTCSS tones, DCS codes and rate, tone burst,
    exceeded deviation, weak signals, noise only and switching chirps."""
    stats.test_start("test_fm")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_fm", f"skipped (no compiler '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_fm_")
    exe = os.path.join(tmpdir, "test_fm")
    r = subprocess.run([cxx, "-O2", "-std=c++17", "-I" + d, os.path.join(here, "gen", "test_fm.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_fm", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
    stats.info("\n".join(l for l in r.stdout.splitlines() if not l.startswith("ok:")))
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_fm", "; ".join(bad[:10]) or "failed")
        return False
    stats.test_pass("test_fm", "DCS words, code table and limits as specified; carrier, peak deviation, CTCSS, DCS, test tone, adjacent channel power, tone burst and pauses measured; nothing found in noise")
    return True


def test_dmr():
    """DMR receiver and transmitter measurements (dmr_phy.h, dmr_rx.h, dmr_link.h,
    dmr_rf.h; TS 102 361-1/-2, EN 300 113) with generated signals: codes of the
    standard, repeater and radios in both time slots, late entry, encryption, control
    blocks; deviation, carrier, clock, power and frequency in the burst, ramps, adjacent
    channel power, test tone set to known values; noise only."""
    stats.test_start("test_dmr")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_dmr", f"skipped (no compiler '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_dmr_")
    exe = os.path.join(tmpdir, "test_dmr")
    r = subprocess.run([cxx, "-O2", "-std=c++17", "-I" + d, os.path.join(here, "gen", "test_dmr.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_dmr", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
    stats.info("\n".join(l for l in r.stdout.splitlines() if not l.startswith("ok:")))
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_dmr", "; ".join(bad[:10]) or "failed")
        return False
    # recording at 16 kS/s, brought to 144 kS/s
    try:
        import numpy as np
        wide = os.path.join(tmpdir, "wide.wav")
        upsample_recording(os.path.join(here, "recordings", "dmr_sample.wav"), wide, 9)
        import wave
        with wave.open(wide, "rb") as w:
            a = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype("<f4") / 32768.0
        a.tofile(os.path.join(tmpdir, "rec.cf32"))
    except ImportError:
        a = None
    if a is not None:
        r = subprocess.run([exe, "rec", os.path.join(tmpdir, "rec.cf32")], capture_output=True, text=True, timeout=120)
        stats.info(r.stdout)
        if r.returncode != 0:
            stats.test_fail("test_dmr", "; ".join(l for l in r.stdout.splitlines() if l.startswith("FAIL")) or "recording failed")
            return False
    stats.test_pass("test_dmr", "codes as in the standard; calls, slots, addresses, alias, encryption and control blocks as sent; deviation, carrier, clock, burst power and frequency, ramps, adjacent channel power and test tone measured; nothing found in noise; recording decoded")
    return True


def test_ysf():
    """C4FM (System Fusion) receiver and transmitter measurements (ysf_phy.h, ysf_rx.h,
    ysf_link.h; Yaesu Amateur Radio Digital Standards 1.02, EN 300 113) with generated
    signals: channel coding, all data types wide and narrow, call signs, speech frames,
    late entry, fading; deviation, carrier, symbol rate, transmit filter, largest
    deviation, adjacent channel power and switching set to known values; noise only."""
    stats.test_start("test_ysf")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_ysf", f"skipped (no compiler '{cxx}')")
        return True
    exe = os.path.join(tempfile.mkdtemp(prefix="tetra_ysf_"), "test_ysf")
    r = subprocess.run([cxx, "-O2", "-std=c++17", "-I" + d, os.path.join(here, "gen", "test_ysf.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_ysf", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
    stats.info("\n".join(l for l in r.stdout.splitlines() if not l.startswith("ok:")))
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_ysf", "; ".join(bad[:10]) or "failed")
        return False
    stats.test_pass("test_ysf", "coding as sent by a radio; all data types, call signs and speech frames as sent; deviation, carrier, symbol rate, transmit filter, largest deviation, adjacent channel power and switching measured; nothing found in noise")
    return True


def test_p25():
    """P25 phase 1 receiver and transmitter measurements (p25_phy.h, p25_rx.h, p25_link.h,
    p25_rf.h; TIA-102.BAAA-A, TIA-102.CAAB-D, TIA-102.CAAA-E) with generated signals: codes against the
    matrices of the standard, addresses, speech frames, encryption, late entry, fading;
    deviation, carrier, symbol rate, transmit filter, adjacent channel power ratio,
    switching and test patterns set to known values; CQPSK told; noise only."""
    stats.test_start("test_p25")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_p25", f"skipped (no compiler '{cxx}')")
        return True
    exe = os.path.join(tempfile.mkdtemp(prefix="tetra_p25_"), "test_p25")
    r = subprocess.run([cxx, "-O2", "-std=c++17", "-I" + d, os.path.join(here, "gen", "test_p25.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_p25", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
    stats.info("\n".join(l for l in r.stdout.splitlines() if not l.startswith("ok:")))
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_p25", "; ".join(bad[:10]) or "failed")
        return False
    stats.test_pass("test_p25", "codes as in the standard; addresses, encryption and speech frames as sent; deviation, carrier, symbol rate, transmit filter, adjacent channel power ratio, switching and test patterns measured; CQPSK told; nothing found in noise")
    return True


def test_nxdn():
    """NXDN receiver and transmitter measurements (nxdn_phy.h, nxdn_rx.h, nxdn_link.h,
    nxdn_rf.h; NXDN TS 1-A, TS 2-A) with generated signals of 4800 and 9600 bit/s: channel
    codes, addresses, speech frames, encryption, late entry, fading, data, control channel;
    symbol levels, carrier, symbol rate, transmit filter, adjacent channel power ratio,
    switching and test patterns set to known values; noise only."""
    stats.test_start("test_nxdn")
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_nxdn", f"skipped (no compiler '{cxx}')")
        return True
    exe = os.path.join(tempfile.mkdtemp(prefix="tetra_nxdn_"), "test_nxdn")
    r = subprocess.run([cxx, "-O2", "-std=c++17", "-I" + d, os.path.join(here, "gen", "test_nxdn.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_nxdn", "compile error: " + r.stderr[-400:])
        return False
    r = subprocess.run([exe], capture_output=True, text=True, timeout=240)
    stats.info("\n".join(l for l in r.stdout.splitlines() if not l.startswith("ok:")))
    if r.returncode != 0:
        bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        stats.test_fail("test_nxdn", "; ".join(bad[:10]) or "failed")
        return False
    stats.test_pass("test_nxdn", "addresses, encryption and speech frames as sent at 4800 and 9600 bit/s; symbol levels, carrier, symbol rate, transmit filter, adjacent channel power ratio, switching and test patterns measured; nothing found in noise")
    return True


def test_map_export():
    """Map export for Google Earth (map_export.h): KMZ and KML with one
    folder per value, no-service points, route, time stamps in UTC and the
    legend/point images in the KMZ; time stamps of new logs (with UTC offset)
    and old logs (local time) both converted correctly."""
    stats.test_start("test_map_export")
    import subprocess, zipfile
    import xml.etree.ElementTree as ET
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    d = os.path.join(root, "decoder_modules", "ch_tetra_demodulator", "src")
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        stats.test_pass("test_map_export", f"skipped (no C++ compiler '{cxx}')")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_map_")
    exe = os.path.join(tmpdir, "test_map_export")
    r = subprocess.run([cxx, "-std=c++17", "-I" + d, "-I" + os.path.join(root, "core", "src"),
                        "-I" + os.path.join(root, "core", "src", "imgui"),
                        os.path.join(here, "gen", "test_map_export.cpp"), "-o", exe],
                       capture_output=True, text=True)
    if r.returncode != 0:
        stats.test_fail("test_map_export", "compile error: " + r.stderr[-400:])
        return False
    font = os.path.join(root, "root", "res", "fonts", "Roboto-Medium.ttf")
    env = dict(os.environ, TZ="Europe/Berlin")
    r = subprocess.run([exe, tmpdir, font], capture_output=True, text=True, timeout=60, env=env)
    stats.info(r.stdout.strip())
    bad = [l for l in r.stdout.splitlines() if l.startswith("FAIL")]
    ns = {"k": "http://www.opengis.net/kml/2.2"}
    try:
        for name in ("drive_new", "drive_old"):
            z = zipfile.ZipFile(os.path.join(tmpdir, name + ".kmz"))
            if z.testzip() is not None:
                bad.append(name + ": KMZ CRC error")
            names = set(z.namelist())
            want = {"doc.kml", "files/dot.png"} | {f"files/legend_{m}.png" for m in ("level", "mer", "ber", "quality", "radio", "cell")}
            if names != want:
                bad.append(f"{name}: KMZ contents {sorted(names)}")
            for n in want - {"doc.kml"}:
                if n in names and not z.read(n).startswith(b"\x89PNG"):
                    bad.append(f"{name}: {n} is no PNG")
            for kind, src in (("kmz", z.read("doc.kml")), ("kml", open(os.path.join(tmpdir, name + ".kml"), "rb").read())):
                doc = ET.fromstring(src).find("k:Document", ns)
                folders = {f.findtext("k:name", None, ns): f for f in doc.findall("k:Folder", ns)}
                exp = ["Level (dBm)", "MER (dB)", "BER", "Quality (CRC errors)", "Serving cell", "No service", "Route"]
                if name == "drive_new":
                    exp.insert(6, "Voice recordings")   # <log>_audio.csv next to this log only
                if list(folders) != exp:
                    bad.append(f"{name}.{kind}: folders {list(folders)}")
                    continue
                for fn in exp[:4]:
                    n = len(folders[fn].findall("k:Placemark", ns))
                    if n != 54:
                        bad.append(f"{name}.{kind}: {fn} has {n} points, expected 54")
                    vis = folders[fn].findtext("k:visibility", None, ns)
                    if vis != ("1" if fn == "MER (dB)" else "0"):
                        bad.append(f"{name}.{kind}: {fn} visibility {vis}")
                    ov = len(folders[fn].findall("k:ScreenOverlay", ns))
                    if ov != (1 if kind == "kmz" else 0):
                        bad.append(f"{name}.{kind}: {fn} has {ov} legends")
                if name == "drive_new":
                    v = folders["Voice recordings"].findall("k:Placemark", ns)
                    desc = v[0].findtext("k:description", "", ns) if v else ""
                    link = '<a href="drive_new_audio.wav">' in desc
                    if len(v) != 1 or v[0].findtext("k:name", "", ns) != "0:00" or "drive_new_audio.wav" not in desc or link != (kind == "kml"):
                        bad.append(f"{name}.{kind}: voice recordings {len(v)} points, {desc!r}")
                if len(folders["No service"].findall("k:Placemark", ns)) != 6:
                    bad.append(f"{name}.{kind}: no-service points")
                when = doc.find("k:Folder/k:Placemark/k:TimeStamp/k:when", ns)
                if when is None or when.text != "2026-07-01T10:00:00Z":
                    bad.append(f"{name}.{kind}: first time stamp {None if when is None else when.text}")
                if "MCC 901 MNC 9999 CC 1, 390.0125 MHz, 2026-07-01" not in (doc.findtext("k:name", "", ns)):
                    bad.append(f"{name}.{kind}: name {doc.findtext('k:name', '', ns)}")
                href = doc.find("k:Style/k:IconStyle/k:Icon/k:href", ns).text
                if (href == "files/dot.png") != (kind == "kmz"):
                    bad.append(f"{name}.{kind}: icon {href}")
    except Exception as ex:
        bad.append(f"exception {ex}")
    if r.returncode != 0 or bad:
        stats.test_fail("test_map_export", "; ".join(bad) or "failed")
        return False
    stats.test_pass("test_map_export", "KMZ/KML folders, legends, time stamps (new and old logs), drive map geometry, tile maths, saved map areas, map image and track correct")
    return True


def test_no_scrollbars():
    """Instrument view like a measuring instrument: no window of any mode, view,
    settings page or dialog needs a scroll bar, at 1920 x 1010 and 1366 x 700
    (laptop with task bar), in English and German. The program reports every
    window whose content does not fit ("inst state" -> overflow)."""
    stats.test_start("test_no_scrollbars")
    tmpdir = tempfile.mkdtemp(prefix="tetra_noscroll_")
    rec = os.path.join(tmpdir, "baseband_438240500Hz_12-00-00_01-01-2026.wav")
    if not upsample_recording(recording(), rec):
        shutil.copyfile(recording(), rec)
    bad = []
    for (w, h) in ((1920, 1010), (1366, 700)):
        cfg = get_base_config()
        cfg["moduleInstances"].pop("Radio", None)
        cfg["streams"].pop("Radio", None)
        cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
        cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
        cfg["source"] = "File"
        cfg["File Source"] = {"path": rec, "filename": rec}
        cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
        cfg["showMenu"] = False
        cfg["windowSize"] = {"w": w, "h": h}
        cfg["maximized"] = False
        cfg["TETRA Analyzer"] = {"instUi": True, "hamMode": True, "startViewV21": True}
        with SDRPPTestContext() as ctx:
            ctx.write_configs(cfg)
            if not ctx.start():
                stats.test_fail("test_no_scrollbars", "SDR++ did not start")
                return False
            ctx.sleep(2.0)
            ctx.module_cmd("File Source", "set_filename", rec)
            ctx.sleep(1.5)
            http_get(ctx.base_url, "/sdr/start")
            ctx.module_cmd("TETRA Analyzer", "set_offset", "-3000")
            ctx.sleep(6.0)

            def check(what):
                ctx.sleep(0.8)
                ov = (ctx.module_cmd("TETRA Analyzer", "inst", "state") or {}).get("overflow", "?")
                if ov:
                    bad.append(f"{w}x{h} {what}: {ov}")

            for lang in ("en", "de"):
                ctx.module_cmd("TETRA Analyzer", "inst", "lang " + lang)
                for mode in (0, 2, 3):
                    ctx.module_cmd("TETRA Analyzer", "inst", "mode %d" % mode)
                    check(f"{lang} mode {mode}")
                ctx.module_cmd("TETRA Analyzer", "inst", "mode 1")
                for view in range(7):
                    ctx.module_cmd("TETRA Analyzer", "inst", "view %d" % view)
                    check(f"{lang} view {view}")
                # cell details and events in the main area (Monitor and Measure)
                for mode in (0, 1):
                    ctx.module_cmd("TETRA Analyzer", "inst", "mode %d" % mode)
                    for page in ("1 0", "1 1", "1 2", "1 3", "2"):
                        ctx.module_cmd("TETRA Analyzer", "inst", "page " + page)
                        check(f"{lang} mode {mode} page {page}")
                ctx.module_cmd("TETRA Analyzer", "inst", "page 0")
                for page in range(21):
                    ctx.module_cmd("TETRA Analyzer", "inst", "settings %d" % page)
                    check(f"{lang} settings page {page}")
                ctx.module_cmd("TETRA Analyzer", "inst", "settings -1")
                ctx.module_cmd("TETRA Analyzer", "inst", "rf 1")
                check(f"{lang} RF / Gain")
                ctx.module_cmd("TETRA Analyzer", "inst", "rf 0")
    if bad:
        stats.test_fail("test_no_scrollbars", "; ".join(bad[:12]))
        return False
    stats.test_pass("test_no_scrollbars", "no scroll bar in any mode, view, cell details / events page, settings page or the RF window at 1920x1010 and 1366x700, EN/DE")
    return True


def test_burst_pages():
    """Burst view of the instrument with bursts measured (the results make it
    long): its pages time mask / transients & noise / modulation & frequency
    fit without a scroll bar at 1920 x 1010 and 1366 x 700, EN/DE."""
    stats.test_start("test_burst_pages")
    try:
        import numpy  # noqa: F401
    except ImportError:
        stats.test_pass("test_burst_pages", "skipped (numpy missing)")
        return True
    tmpdir = tempfile.mkdtemp(prefix="tetra_burstpg_")
    rec = os.path.join(tmpdir, "baseband_430000000Hz_12-00-00_01-01-2026.wav")
    make_burst_recording(rec, seconds=12.0)
    bad = []
    nfull = 0
    for (w, h) in ((1920, 1010), (1366, 700)):
        cfg = get_base_config()
        cfg["moduleInstances"].pop("Radio", None)
        cfg["streams"].pop("Radio", None)
        cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
        cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
        cfg["source"] = "File"
        cfg["File Source"] = {"path": rec, "filename": rec}
        cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
        cfg["showMenu"] = False
        cfg["windowSize"] = {"w": w, "h": h}
        cfg["maximized"] = False
        cfg["TETRA Analyzer"] = {"instUi": True, "hamMode": True, "startViewV21": True}
        with SDRPPTestContext() as ctx:
            ctx.write_configs(cfg)
            if not ctx.start():
                stats.test_fail("test_burst_pages", "SDR++ did not start")
                return False
            ctx.sleep(2.0)
            ctx.module_cmd("File Source", "set_filename", rec)
            ctx.sleep(1.5)
            http_get(ctx.base_url, "/sdr/start")
            ctx.module_cmd("TETRA Analyzer", "inst", "mode 1")
            ctx.module_cmd("TETRA Analyzer", "inst", "view 3")
            ctx.module_cmd("TETRA Analyzer", "set_burst_freq", "430000000")
            t0 = time.time()
            while time.time() - t0 < 20.0:
                ctx.sleep(1.0)
                m = ctx.module_cmd("TETRA Analyzer", "get_measurements") or {}
                nfull = m.get("burst_n_full", 0) or 0
                if nfull >= 20:
                    break
            if nfull < 20:
                stats.test_fail("test_burst_pages", "no bursts measured (%s)" % nfull)
                return False
            for lang in ("en", "de"):
                ctx.module_cmd("TETRA Analyzer", "inst", "lang " + lang)
                for pg in range(3):
                    ctx.module_cmd("TETRA Analyzer", "inst", "burstpage %d" % pg)
                    ctx.sleep(0.8)
                    ov = (ctx.module_cmd("TETRA Analyzer", "inst", "state") or {}).get("overflow", "?")
                    if ov:
                        bad.append(f"{w}x{h} {lang} page {pg}: {ov}")
    if bad:
        stats.test_fail("test_burst_pages", "; ".join(bad[:12]))
        return False
    stats.test_pass("test_burst_pages", "burst view with measured bursts: all three pages without a scroll bar at 1920x1010 and 1366x700, EN/DE")
    return True


def test_vem_gaps():
    """Samples lost before the analysis (here: cut out of the recording, as a
    USB overflow of the SDR does): the slot grid of the downlink jumps, the
    burst before the jump is left out of the modulation accuracy and the gap
    is counted. Control: the same recording without a cut has no gap (the
    restart of the looped file is reported by the file source)."""
    stats.test_start("test_vem_gaps")
    try:
        import numpy as np
        import wave
    except ImportError:
        stats.test_pass("test_vem_gaps", "skipped (numpy missing)")
        return True
    src = recording()
    tmpdir = tempfile.mkdtemp(prefix="tetra_gap_")
    full = os.path.join(tmpdir, "full", "baseband_438240500Hz_12-00-00_01-01-2026.wav")
    cut = os.path.join(tmpdir, "cut", "baseband_438240500Hz_12-00-00_01-01-2026.wav")
    os.makedirs(os.path.dirname(full)); os.makedirs(os.path.dirname(cut))
    if not upsample_recording(src, full):
        stats.test_pass("test_vem_gaps", "skipped (recording not usable)")
        return True
    with wave.open(full, "rb") as w:
        fs, n = w.getframerate(), w.getnframes()
        a = np.frombuffer(w.readframes(n), dtype="<i2").reshape(-1, 2)
    # 5.44 ms out every 0.75 s (as in a real 12 MS/s recording with USB overflows);
    # the analysis takes 0.3 s pieces of the faster than real time playback
    cl, step = int(round(0.00544 * fs)), int(0.75 * fs)
    b = np.concatenate([a[i:i + step - cl] for i in range(0, n, step)])
    with wave.open(cut, "wb") as w:
        w.setnchannels(2); w.setsampwidth(2); w.setframerate(fs); w.writeframes(b.tobytes())

    def run(rec, secs):
        cfg = get_base_config()
        cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
        cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
        cfg["source"] = "File"
        cfg["File Source"] = {"path": rec, "filename": rec}
        cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
        last = {}
        with SDRPPTestContext() as ctx:
            ctx.write_configs(cfg)
            if not ctx.start():
                return None
            ctx.sleep(1.0)
            ctx.module_cmd("File Source", "set_filename", rec)
            ctx.sleep(1.5)
            http_get(ctx.base_url, "/sdr/start")
            ctx.module_cmd("TETRA Analyzer", "set_offset", "-3000")
            t0 = time.time()
            while time.time() - t0 < secs:
                ctx.sleep(1.0)
                m = ctx.module_cmd("TETRA Analyzer", "get_measurements") or {}
                if m.get("vem_measured") is not None:
                    last = m
                if last.get("vem_grid_jumps", 0) >= 1 and rec == cut:
                    break
            if log_has_crash(ctx):
                return None
        return last

    mc = run(cut, 60.0)
    mf = run(full, 25.0)
    if mc is None or mf is None:
        stats.test_fail("test_vem_gaps", "SDR++ did not start or crashed")
        return False
    problems = []
    if mc.get("vem_grid_jumps", 0) < 1:
        problems.append(f"gap not found (grid jumps {mc.get('vem_grid_jumps')}, measured {mc.get('vem_measured')})")
    if mc.get("vem_n", 0) > 0 and mc.get("vem_peak_pct", 999) >= 30.0:
        problems.append(f"burst over the gap counted (peak {mc.get('vem_peak_pct')} %)")
    if mf.get("vem_measured", 0) < 20:
        problems.append(f"control: too few bursts measured ({mf.get('vem_measured')})")
    if mf.get("vem_grid_jumps", 0) != 0:
        problems.append(f"control: {mf.get('vem_grid_jumps')} gap(s) without a gap (file restart not taken as reported)")
    if problems:
        stats.test_fail("test_vem_gaps", "; ".join(problems))
        return False
    stats.test_pass("test_vem_gaps", f"gap found ({mc.get('vem_grid_jumps')}x, peak {mc.get('vem_peak_pct')} %, "
                    f"{mc.get('vem_rej_break')} bursts left out); control without gap: 0 of {mf.get('vem_measured')} bursts")
    return True

def test_iq_recording():
    """Softkey I/Q recording: a config without a Recorder instance (as after an
    update) gets one when the key is pressed; the recording runs, shows in the
    state and leaves a baseband WAV file after the stop; the message line then
    offers "Open folder"."""
    stats.test_start("test_iq_recording")
    tmpdir = tempfile.mkdtemp(prefix="tetra_iqrec_")
    rec = os.path.join(tmpdir, "baseband_438240500Hz_12-00-00_01-01-2026.wav")
    if not upsample_recording(recording(), rec):
        shutil.copyfile(recording(), rec)
    cfg = get_base_config()
    cfg["moduleInstances"].pop("Radio", None)
    cfg["moduleInstances"].pop("Recorder", None)
    cfg["streams"].pop("Radio", None)
    cfg["moduleInstances"]["TETRA Analyzer"] = {"module": "ch_tetra_demodulator", "enabled": True}
    cfg["moduleInstances"]["File Source"] = {"module": "file_source", "enabled": True}
    cfg["source"] = "File"
    cfg["File Source"] = {"path": rec, "filename": rec}
    cfg["streams"]["TETRA Analyzer"] = {"muted": False, "sink": "None", "volume": 1.0}
    cfg["showMenu"] = False
    cfg["TETRA Analyzer"] = {"instUi": True, "hamMode": True, "startViewV21": True}
    with SDRPPTestContext() as ctx:
        ctx.write_configs(cfg)
        if not ctx.start():
            stats.test_fail("test_iq_recording", "SDR++ did not start")
            return False
        ctx.sleep(2.0)
        ctx.module_cmd("File Source", "set_filename", rec)
        ctx.sleep(1.5)
        http_get(ctx.base_url, "/sdr/start")
        ctx.sleep(2.0)
        ctx.module_cmd("TETRA Analyzer", "inst", "mode 1")
        ctx.module_cmd("TETRA Analyzer", "inst", "iqrec 1")
        ctx.sleep(3.0)
        st = ctx.module_cmd("TETRA Analyzer", "inst", "state") or {}
        if not st.get("iqrecAvail"):
            stats.test_fail("test_iq_recording", "recorder module not available")
            return False
        if not st.get("iqrec"):
            stats.test_fail("test_iq_recording", "recording did not start: %s" % st)
            return False
        ctx.module_cmd("TETRA Analyzer", "inst", "iqrec 0")
        ctx.sleep(1.5)
        st = ctx.module_cmd("TETRA Analyzer", "inst", "state") or {}
        if st.get("iqrec"):
            stats.test_fail("test_iq_recording", "recording did not stop")
            return False
        if not st.get("fileNotice"):
            stats.test_fail("test_iq_recording", "no 'saved ... Open folder' notice in the message line")
            return False
        wavs = [os.path.join(dp, f) for dp, _, fs in os.walk(ctx.temp_dir) for f in fs if f.startswith("baseband_") and f.endswith(".wav")]
        size = max([os.path.getsize(f) for f in wavs] or [0])
        if size < 1000000:
            stats.test_fail("test_iq_recording", "no WAV file written (%d bytes)" % size)
            return False

        # lossless packing after the stop: .wav.zst, checked, the .wav deleted; it plays again
        ctx.module_cmd("Recorder", "pack", "1")
        ctx.sleep(1.1)   # another file name (seconds in the name)
        ctx.module_cmd("TETRA Analyzer", "inst", "iqrec 1")
        ctx.sleep(3.0)
        ctx.module_cmd("TETRA Analyzer", "inst", "iqrec 0")
        rs = {}
        t0 = time.time()
        while time.time() - t0 < 60:
            rs = ctx.module_cmd("Recorder", "status") or {}
            if rs.get("packDone", 0) >= 1 and not rs.get("packing"):
                break
            ctx.sleep(0.5)
        zst, wav2 = rs.get("packFile", ""), rs.get("file", "")
        if rs.get("packDone", 0) < 1 or rs.get("packError") or not zst.endswith(".wav.zst"):
            stats.test_fail("test_iq_recording", "packing did not finish: %s" % rs)
            return False
        if not os.path.exists(zst) or os.path.exists(wav2) or os.path.exists(zst + ".part"):
            stats.test_fail("test_iq_recording", "after packing: .zst %s, .wav still there %s" % (os.path.exists(zst), os.path.exists(wav2)))
            return False
        zsize = os.path.getsize(zst)
        # the packed recording plays: the decoder locks on it again
        http_get(ctx.base_url, "/sdr/stop")
        ctx.sleep(1.0)
        ctx.module_cmd("File Source", "set_filename", zst)
        ctx.sleep(1.5)
        http_get(ctx.base_url, "/sdr/start")
        # locked and the TDMA frame number running on (a stale state would stand still)
        def tdma():
            g = ctx.module_cmd("TETRA Analyzer", "get_status") or {}
            if g.get("decoder_state") != "locked":
                return None
            return (g.get("hyperframe"), g.get("multiframe"), g.get("frame"))
        locked = False
        t0 = time.time()
        while time.time() - t0 < 30 and not locked:
            ctx.sleep(1.0)
            a1 = tdma()
            ctx.sleep(1.0)
            a2 = tdma()
            locked = a1 is not None and a2 is not None and a1 != a2
        if not locked:
            stats.test_fail("test_iq_recording", "packed recording %s does not play (decoder not locked)" % os.path.basename(zst))
            return False
    stats.test_pass("test_iq_recording", "recorder created on demand, %.1f MB baseband WAV written, start/stop in the state, notice with Open folder; "
                    "packed to %.1f MB .wav.zst, WAV deleted after the check, plays again (decoder locked)" % (size / 1e6, zsize / 1e6))
    return True


if __name__ == "__main__":
    if not STATS_MODE:
        stats.verbose = True
        stats.section("SDR++ Air Interface Analyzer tests")
    r1 = test_fresh_start()
    r2 = test_tetra_chain()
    r3 = test_bursts()
    r4 = test_timing_multipath()
    r5 = test_layout_stability()
    r6 = test_instrument_ui()
    r7 = test_listen_mute()
    r8 = test_clock_cal()
    r9 = test_map_export()
    r10 = test_ul_vem()
    r11 = test_no_scrollbars()
    r12 = test_iq_recording()
    r13 = test_burst_pages()
    r14 = test_vem_gaps()
    r15 = test_voice_recorder()
    r16 = test_dmo()
    r17 = test_m17()
    r18 = test_fm()
    r19 = test_dmr()
    r20 = test_ysf()
    r21 = test_p25()
    r22 = test_nxdn()
    res = [r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11, r12, r13, r14, r15, r16, r17, r18, r19, r20, r21, r22]
    ok = all(res)
    stats.final_summary(len(res), sum(int(r) for r in res), sum(int(not r) for r in res))
    sys.exit(0 if ok else 1)
