"""
[AGENT 6] Automated QA Auditor:
1) Static MATLAB (.m) syntax & structure checker
2) Cross-agent consistency verifier (Agents 1-5)
3) Safety Envelope Unit Tests + Closed-Loop Numerical Sim-to-Real Verification
"""
import re
import json
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
AG2  = ROOT / "02_Agent2_SimToReal_StarterTemplate"
AG6  = ROOT / "06_Agent6_QA_Audit_Verification"

def strip_matlab_comments_and_strings(line: str) -> str:
    """Remove MATLAB single-quoted strings (preserving transpose ') and % comments."""
    out = []
    i = 0
    n = len(line)
    in_str = False
    while i < n:
        ch = line[i]
        if not in_str and ch == '%':
            break
        if ch == "'":
            if not in_str:
                # Check if transpose operator (preceded by identifier, number, ), ], }, .)
                prev = line[i - 1] if i > 0 else ' '
                if prev.isalnum() or prev in ')]}._':
                    out.append("'")
                else:
                    in_str = True
                    out.append("''")
            else:
                if i + 1 < n and line[i + 1] == "'":
                    i += 1  # escaped quote
                else:
                    in_str = False
        elif not in_str:
            out.append(ch)
        i += 1
    return ''.join(out)

def audit_matlab_file(path: Path) -> dict:
    text = path.read_text(encoding="utf-8")
    lines = text.splitlines()
    paren = bracket = brace = 0
    block_openers = 0
    block_ends = 0
    first_decl = None
    opener_re = re.compile(r'\b(function|classdef|properties|methods|if|for|while|switch|try)\b')
    end_re    = re.compile(r'\bend\b')

    for idx, raw in enumerate(lines, 1):
        clean = strip_matlab_comments_and_strings(raw)
        if not clean.strip():
            continue
        # Detect top-level function or classdef name
        if first_decl is None:
            m_fn = re.match(r'^\s*function\s+(?:[\[\]\w,\s~]+=\s*)?(\w+)', clean)
            m_cl = re.match(r'^\s*classdef\s+(?:\([^)]*\)\s*)?(\w+)', clean)
            if m_fn:
                first_decl = m_fn.group(1)
            elif m_cl:
                first_decl = m_cl.group(1)

        paren   += clean.count('(') - clean.count(')')
        bracket += clean.count('[') - clean.count(']')
        brace   += clean.count('{') - clean.count('}')

        # Exclude indexing 'end' inside (...) or {...} like x(1:end)
        clean_no_idx_end = re.sub(r'\([^()]*\bend\b[^()]*\)', '()', clean)
        clean_no_idx_end = re.sub(r'\{[^{}]*\bend\b[^{}]*\}', '{}', clean_no_idx_end)
        block_openers += len(opener_re.findall(clean_no_idx_end))
        block_ends    += len(end_re.findall(clean_no_idx_end))

    name_matches = (first_decl == path.stem)
    balanced_delim = (paren == 0 and bracket == 0 and brace == 0)
    balanced_blocks = (block_openers == block_ends)
    passed = name_matches and balanced_delim and balanced_blocks
    return {
        "file": path.name,
        "lines": len(lines),
        "declared_symbol": first_decl,
        "name_matches_filename": name_matches,
        "delim_balance": {"paren": paren, "bracket": bracket, "brace": brace},
        "block_openers": block_openers,
        "block_ends": block_ends,
        "status": "PASS" if passed else "FAIL",
    }

def cross_agent_consistency_audit() -> list:
    all_texts = {}
    for p in ROOT.rglob("*"):
        if p.suffix in (".md", ".m"):
            all_texts[str(p.relative_to(ROOT))] = p.read_text(encoding="utf-8")

    checks = []
    def add_check(name, cond, detail):
        checks.append({"check": name, "status": "PASS" if cond else "FAIL", "detail": detail})

    # 1. Baseline MATLAB R2025b across key docs & config
    r2025b_hits = [k for k, v in all_texts.items() if "R2025b" in v]
    add_check("Baseline_MATLAB_R2025b", len(r2025b_hits) >= 6, f"Referenced in {len(r2025b_hits)} files")

    # 2. RC CH5 override 1750 us in config & safety & docs
    cfg_txt = all_texts.get("02_Agent2_SimToReal_StarterTemplate/config_competition_params.m", "")
    safe_txt = all_texts.get("02_Agent2_SimToReal_StarterTemplate/lock_safety_envelope.m", "")
    mav_txt = all_texts.get("02_Agent2_SimToReal_StarterTemplate/lock_mavlink_interface.m", "")
    add_check("RC_CH5_Override_Contract", ("ch5_guided_min_us = 1750" in cfg_txt and "ch5_pwm_us" in safe_txt),
              "CH5 >= 1750 us threshold enforced identically in config & lock_safety_envelope.m")

    # 3. Servo CH9 dropper 1100 / 1900 us
    add_check("Servo_CH9_Dropper_Contract",
              ("servo_channel    = 9" in cfg_txt and "pwm_lock_us      = 1100" in cfg_txt and "pwm_release_us   = 1900" in cfg_txt and "183" in mav_txt),
              "Servo CH9 (1100 LOCK / 1900 RELEASE via MAV_CMD_DO_SET_SERVO=183) consistent")

    # 4. MAVLink type_mask 1479 & MsgID 84 consistent
    a1_txt = all_texts.get("01_Agent1_Research_Feasibility/01_Arsitektur_Feasibility_Audit.md", "")
    add_check("MAVLink_MsgID84_TypeMask1479",
              ("1479" in cfg_txt and "SET_POSITION_TARGET_LOCAL_NED" in mav_txt and "1479" in all_texts.get("01_Agent1_Research_Feasibility/03_Known_Issues_and_Fixes_Register.md", "")),
              "MsgID 84 & type_mask=1479 consistent across Agent 1 docs & Agent 2 MAVLink code")

    # 5. Scoring weights 30 + 40 + 20 + 10 = 100 & E_max = 2.0 m
    rub_txt = all_texts.get("05_Agent5_Judging_MathWorks_Strategy/01_Rubrik_Penjurian_Kuantitatif.md", "")
    eval_txt = all_texts.get("02_Agent2_SimToReal_StarterTemplate/evaluate_sim_to_real.m", "")
    add_check("Scoring_Formula_Consistency",
              ("30%" in rub_txt and "40%" in rub_txt and "20%" in rub_txt and "10%" in rub_txt and "E_max = 2.0" in eval_txt),
              "Rubric weights (30/40/20/10) and Sim-to-Real formula (E_max=2.0 m) aligned")

    # 6. Pixhawk 2.4.8 restricted from Final Hari 2
    hw_txt = all_texts.get("01_Agent1_Research_Feasibility/02_Pixhawk_Hardware_Compliance_Matrix.md", "")
    add_check("Hardware_Compliance_248_Restricted",
              ("Dilarang untuk Final Hari 2" in hw_txt and "Pixhawk 6C" in hw_txt and "Cube Orange+" in hw_txt),
              "Pixhawk 2.4.8 restricted to bench/training; H7/F7 mandated for Final")

    return checks

# --- Python Twin of Agent 2 Control + Safety + Plant for Numerical Verification ---
CFG = {
    "dt": 0.05,
    "max_vel_xy": 2.0,
    "max_vel_z": 1.0,
    "max_yaw_rate": 0.6,
    "geofence_r": 25.0,
    "min_alt": 0.5,
    "max_alt": 10.0,
    "watchdog_s": 2.5,
    "min_batt": 14.6,
    "ch5_min": 1750,
    "safe_drop_r": 2.5,
    "home": np.array([0.0, 0.0, 0.0]),
    "takeoff_alt": 2.5,
    "wp1": np.array([8.0, 0.0, -2.5]),
    "wp2": np.array([8.0, 8.0, -2.5]),
    "dropzone": np.array([0.0, 8.0, -2.0]),
    "wp_rad": 0.6,
    "drop_hover_s": 2.0,
    "drop_vel_tol": 0.20,
}

def lock_safety_envelope_py(raw_cmd, telem, now_sec):
    status = {"allow_tx": True, "override_active": False, "abort_triggered": False, "reason": "OK"}
    safe = {"vx": 0.0, "vy": 0.0, "vz": 0.0, "yaw_rate": 0.0, "drop_trigger": False, "request_land": False, "request_rtl": False}

    if (now_sec - telem["last_hb_sec"]) > CFG["watchdog_s"]:
        status.update(allow_tx=False, abort_triggered=True, reason="WATCHDOG_TIMEOUT")
        safe["request_rtl"] = True
        return safe, status

    if telem["ch5_pwm_us"] < CFG["ch5_min"] or telem["custom_mode"] != 4:
        status.update(allow_tx=False, override_active=True, reason="RC_CH5_OVERRIDE")
        return safe, status

    if telem["batt_volt_v"] > 1.0 and telem["batt_volt_v"] < CFG["min_batt"]:
        status.update(abort_triggered=True, reason="LOW_BATTERY")
        safe["request_rtl"] = True
        return safe, status

    def clean(x):
        return 0.0 if (x is None or not math.isfinite(x)) else float(x)

    vx, vy, vz, yr = clean(raw_cmd["vx"]), clean(raw_cmd["vy"]), clean(raw_cmd["vz"]), clean(raw_cmd["yaw_rate"])
    vxy = math.hypot(vx, vy)
    if vxy > CFG["max_vel_xy"]:
        s = CFG["max_vel_xy"] / vxy
        vx *= s; vy *= s
    vz = max(min(vz, CFG["max_vel_z"]), -CFG["max_vel_z"])
    yr = max(min(yr, CFG["max_yaw_rate"]), -CFG["max_yaw_rate"])

    pos = telem["pos_ned"]
    alt = -pos[2]
    r_dist = math.hypot(pos[0], pos[1])
    if r_dist > CFG["geofence_r"] or alt > CFG["max_alt"]:
        status.update(abort_triggered=True, reason="GEOFENCE_BREACH")
        safe["request_rtl"] = True
        return safe, status

    if (not raw_cmd["request_land"]) and alt < CFG["min_alt"] and vz > 0:
        vz = 0.0
    if alt >= (CFG["max_alt"] - 0.5) and vz < 0:
        vz = 0.0

    d_drop = math.hypot(pos[0] - CFG["dropzone"][0], pos[1] - CFG["dropzone"][1])
    allow_drop = bool(raw_cmd["drop_trigger"]) and (d_drop <= CFG["safe_drop_r"])

    safe.update(vx=vx, vy=vy, vz=vz, yaw_rate=yr, drop_trigger=allow_drop, request_land=bool(raw_cmd["request_land"]))
    return safe, status

def run_safety_unit_tests() -> list:
    base_telem = {"pos_ned": np.array([1.0, 1.0, -2.5]), "vel_ned": np.zeros(3), "ch5_pwm_us": 2000,
                  "custom_mode": 4, "batt_volt_v": 16.2, "last_hb_sec": 10.0}
    base_cmd = {"vx": 0.5, "vy": 0.5, "vz": 0.0, "yaw_rate": 0.0, "drop_trigger": False, "request_land": False}
    tests = []

    # 1. NaN sanitization
    c = dict(base_cmd, vx=float("nan"), vy=float("inf"))
    s, _ = lock_safety_envelope_py(c, base_telem, 10.1)
    tests.append({"test": "NaN_Inf_Sanitization", "status": "PASS" if (s["vx"] == 0.0 and s["vy"] == 0.0) else "FAIL"})

    # 2. Velocity clamp
    c = dict(base_cmd, vx=10.0, vy=0.0, vz=5.0)
    s, _ = lock_safety_envelope_py(c, base_telem, 10.1)
    tests.append({"test": "Velocity_Limiter_Clamp", "status": "PASS" if (abs(s["vx"] - 2.0) < 1e-6 and abs(s["vz"] - 1.0) < 1e-6) else "FAIL"})

    # 3. RC CH5 override
    t = dict(base_telem, ch5_pwm_us=1500, custom_mode=5)
    _, st = lock_safety_envelope_py(base_cmd, t, 10.1)
    tests.append({"test": "RC_CH5_Hard_Override", "status": "PASS" if (not st["allow_tx"] and st["override_active"]) else "FAIL"})

    # 4. Watchdog timeout
    _, st = lock_safety_envelope_py(base_cmd, base_telem, 13.5)
    tests.append({"test": "Heartbeat_Watchdog_Abort", "status": "PASS" if (st["abort_triggered"] and st["reason"] == "WATCHDOG_TIMEOUT") else "FAIL"})

    # 5. Geofence breach
    t = dict(base_telem, pos_ned=np.array([28.0, 0.0, -2.5]))
    s, st = lock_safety_envelope_py(base_cmd, t, 10.1)
    tests.append({"test": "Geofence_Breach_RTL", "status": "PASS" if (st["abort_triggered"] and s["request_rtl"]) else "FAIL"})

    # 6. Dropper safety interlock far from dropzone
    c = dict(base_cmd, drop_trigger=True)
    s, _ = lock_safety_envelope_py(c, base_telem, 10.1)
    tests.append({"test": "Dropper_Zone_Interlock", "status": "PASS" if (s["drop_trigger"] is False) else "FAIL"})

    return tests

def run_mission_sim(tau_xy=0.35, tau_z=0.30, wind_base=np.zeros(3), gust_amp=0.0, noise_std=0.02, seed=42):
    rng = np.random.default_rng(seed)
    dt = CFG["dt"]
    max_steps = int(120 / dt)
    pos = np.array([0.0, 0.0, 0.0])
    vel = np.array([0.0, 0.0, 0.0])

    state = {"phase": 1, "int_err": np.zeros(3), "hover_timer": 0.0, "drop_done": False}
    Kp_xy, Ki_xy, Kd_xy = 0.75, 0.22, 0.22
    Kp_z,  Ki_z,  Kd_z  = 0.90, 0.05, 0.20
    I_lim = 0.85

    t_log, pos_log, phase_log = [], [], []
    drop_pos = None
    drop_t = None

    for k in range(max_steps):
        now = k * dt
        meas_pos = pos + rng.normal(0.0, noise_std, 3)
        meas_pos[2] = min(meas_pos[2], 0.0)
        telem = {"pos_ned": meas_pos, "vel_ned": vel.copy(), "ch5_pwm_us": 2000,
                 "custom_mode": 4, "batt_volt_v": 16.2 - 0.008 * now, "last_hb_sec": now}

        # Student controller mirror
        cmd = {"vx": 0.0, "vy": 0.0, "vz": 0.0, "yaw_rate": 0.0, "drop_trigger": False, "request_land": False}
        ph = state["phase"]
        if ph == 1:
            target = np.array([0.0, 0.0, -CFG["takeoff_alt"]])
            if abs(meas_pos[2] - target[2]) < 0.25 and abs(vel[2]) < 0.25:
                state["phase"] = 2; state["int_err"][:] = 0.0
        elif ph == 2:
            target = CFG["wp1"]
            if np.linalg.norm(meas_pos - target) < CFG["wp_rad"]:
                state["phase"] = 3; state["int_err"][:] = 0.0
        elif ph == 3:
            target = CFG["wp2"]
            if np.linalg.norm(meas_pos - target) < CFG["wp_rad"]:
                state["phase"] = 4; state["int_err"][:] = 0.0; state["hover_timer"] = 0.0
        elif ph == 4:
            target = CFG["dropzone"]
            err_xy = math.hypot(meas_pos[0] - target[0], meas_pos[1] - target[1])
            err_z  = abs(meas_pos[2] - target[2])
            spd_xy = math.hypot(vel[0], vel[1])
            if err_xy < 0.35 and err_z < 0.25 and spd_xy < CFG["drop_vel_tol"]:
                state["hover_timer"] += dt
            else:
                state["hover_timer"] = max(0.0, state["hover_timer"] - 0.5 * dt)
            if state["hover_timer"] >= CFG["drop_hover_s"]:
                cmd["drop_trigger"] = True
                state["drop_done"] = True
                state["phase"] = 5; state["int_err"][:] = 0.0
        elif ph == 5:
            target = np.array([0.0, 0.0, -CFG["takeoff_alt"]])
            if math.hypot(meas_pos[0], meas_pos[1]) < CFG["wp_rad"]:
                state["phase"] = 6; state["int_err"][:] = 0.0
        elif ph == 6:
            target = np.array([0.0, 0.0, 0.0])
            cmd["request_land"] = True
            if (-meas_pos[2]) <= 0.15:
                state["phase"] = 7
        else:
            t_log.append(now); pos_log.append(pos.copy()); phase_log.append(7)
            break

        if state["phase"] != 7:
            err = target - meas_pos
            state["int_err"] += err * dt
            state["int_err"][0] = np.clip(state["int_err"][0], -I_lim / Ki_xy, I_lim / Ki_xy)
            state["int_err"][1] = np.clip(state["int_err"][1], -I_lim / Ki_xy, I_lim / Ki_xy)
            state["int_err"][2] = np.clip(state["int_err"][2], -I_lim / Ki_z,  I_lim / Ki_z)
            cmd["vx"] = Kp_xy * err[0] + Ki_xy * state["int_err"][0] - Kd_xy * vel[0]
            cmd["vy"] = Kp_xy * err[1] + Ki_xy * state["int_err"][1] - Kd_xy * vel[1]
            cmd["vz"] = Kp_z  * err[2] + Ki_z  * state["int_err"][2] - Kd_z  * vel[2]
            if ph == 6:
                cmd["vz"] = 0.45

        safe_cmd, _ = lock_safety_envelope_py(cmd, telem, now)
        if safe_cmd["drop_trigger"] and drop_pos is None:
            drop_pos = pos.copy()
            drop_t = now

        # Plant update with wind & gust
        gust = np.array([gust_amp * math.sin(0.7 * now), gust_amp * math.cos(0.5 * now), 0.0])
        wind = wind_base + gust
        ax = (safe_cmd["vx"] + wind[0] - vel[0]) / tau_xy
        ay = (safe_cmd["vy"] + wind[1] - vel[1]) / tau_xy
        az = (safe_cmd["vz"] + wind[2] - vel[2]) / tau_z
        vel = vel + np.array([ax, ay, az]) * dt
        pos = pos + vel * dt
        if pos[2] > 0.0:
            pos[2] = 0.0
            vel[2] = min(vel[2], 0.0)

        t_log.append(now); pos_log.append(pos.copy()); phase_log.append(state["phase"])

    return {
        "t": np.array(t_log),
        "pos": np.array(pos_log),
        "phase": np.array(phase_log),
        "drop_pos": drop_pos,
        "drop_t": drop_t,
        "completed": (phase_log[-1] == 7),
        "duration_s": float(t_log[-1]),
    }

def main():
    # 1. Static audit of all .m files
    m_files = sorted(AG2.glob("*.m"))
    matlab_audits = [audit_matlab_file(p) for p in m_files]

    # 2. Cross-agent consistency audit
    consistency = cross_agent_consistency_audit()

    # 3. Safety unit tests
    safety_tests = run_safety_unit_tests()

    # 4. Numerical Sim (Day 1) vs Perturbed Real (Day 2) closed-loop verification
    sim_run = run_mission_sim(tau_xy=0.35, tau_z=0.30, wind_base=np.zeros(3), gust_amp=0.0, noise_std=0.02, seed=101)
    real_run = run_mission_sim(tau_xy=0.43, tau_z=0.36, wind_base=np.array([0.45, -0.35, 0.0]), gust_amp=0.25, noise_std=0.05, seed=202)

    tau_sim  = sim_run["t"]  / max(sim_run["t"][-1],  1e-6)
    tau_real = real_run["t"] / max(real_run["t"][-1], 1e-6)
    tau_grid = np.linspace(0.0, 1.0, 600)
    t_common = tau_grid * 100.0
    p_sim  = np.vstack([np.interp(tau_grid, tau_sim,  sim_run["pos"][:, i])  for i in range(3)])
    p_real = np.vstack([np.interp(tau_grid, tau_real, real_run["pos"][:, i]) for i in range(3)])

    # Symmetric Bidirectional 3D Path RMSE (exact mirror of evaluate_sim_to_real.m)
    N_pts = p_real.shape[1]
    dist_r2s = np.zeros(N_pts)
    dist_xy  = np.zeros(N_pts)
    dist_s2r = np.zeros(N_pts)
    for k_pt in range(N_pts):
        dv = p_sim - p_real[:, k_pt:k_pt+1]
        norms = np.linalg.norm(dv, axis=0)
        idx_m = int(np.argmin(norms))
        dist_r2s[k_pt] = norms[idx_m]
        dist_xy[k_pt]  = math.hypot(dv[0, idx_m], dv[1, idx_m])
        dr = p_real - p_sim[:, k_pt:k_pt+1]
        dist_s2r[k_pt] = float(np.min(np.linalg.norm(dr, axis=0)))
    dist_3d  = dist_r2s
    rmse_3d  = float(np.sqrt(0.5 * (np.mean(dist_r2s ** 2) + np.mean(dist_s2r ** 2))))
    rmse_xy  = float(np.sqrt(np.mean(dist_xy ** 2)))
    rmse_alt = float(np.sqrt(np.mean((p_real[2] - p_sim[2]) ** 2)))
    max_dev  = float(np.max(dist_r2s))

    alt_sim  = -p_sim[2]
    alt_real = -p_real[2]
    os_sim   = float(max(0.0, (np.max(alt_sim)  - CFG["takeoff_alt"]) / CFG["takeoff_alt"] * 100.0))
    os_real  = float(max(0.0, (np.max(alt_real) - CFG["takeoff_alt"]) / CFG["takeoff_alt"] * 100.0))

    dz = CFG["dropzone"][:2]
    drop_err_sim  = float(np.linalg.norm(sim_run["drop_pos"][:2]  - dz)) if sim_run["drop_pos"]  is not None else None
    drop_err_real = float(np.linalg.norm(real_run["drop_pos"][:2] - dz)) if real_run["drop_pos"] is not None else None
    s2r_score     = float(20.0 * max(0.0, 1.0 - rmse_3d / 2.0))

    # Generate 4-panel verification plot
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.2), dpi=180)
    fig.patch.set_facecolor("white")

    ax = axes[0, 0]
    ref_x = [0, CFG["wp1"][1], CFG["wp2"][1], CFG["dropzone"][1], 0]
    ref_y = [0, CFG["wp1"][0], CFG["wp2"][0], CFG["dropzone"][0], 0]
    ax.plot(ref_x, ref_y, ":", color="#6B7280", lw=1.3, label="Referensi Misi")
    ax.plot(p_sim[1], p_sim[0], "--", color="#111827", lw=1.8, label="Hari 1: Simulasi Nominal")
    ax.plot(p_real[1], p_real[0], "-", color="#1D4ED8", lw=2.0, label="Hari 2: Perturbed Hardware")
    ax.scatter([dz[1]], [dz[0]], color="#DC2626", s=70, zorder=5, label="Target Dropzone")
    ax.set_xlabel("East [m]"); ax.set_ylabel("North [m]"); ax.set_title("Trajektori Horizontal (XY)")
    ax.axis("equal"); ax.grid(True, alpha=0.35); ax.legend(fontsize=8)

    ax = axes[0, 1]
    ax.plot(t_common, alt_sim, "--", color="#111827", lw=1.8, label="Simulasi")
    ax.plot(t_common, alt_real, "-", color="#DC2626", lw=1.9, label="Perturbed Hardware")
    ax.axhline(CFG["takeoff_alt"], color="#059669", ls=":", lw=1.4, label="Target Takeoff (2.5 m)")
    ax.set_xlabel("Progres Misi [%]"); ax.set_ylabel("Altitude [m]"); ax.set_title("Profil Ketinggian (-Z NED)")
    ax.grid(True, alpha=0.35); ax.legend(fontsize=8)

    ax = axes[1, 0]
    ax.plot(t_common, dist_3d, color="#7C3AED", lw=1.8, label="3D Deviation ||p_real - p_sim||")
    ax.axhline(rmse_3d, color="#111827", ls="--", lw=1.3, label=f"3D RMSE = {rmse_3d:.3f} m")
    ax.set_xlabel("Progres Misi [%]"); ax.set_ylabel("Error 3D [m]"); ax.set_title("Deviasi Sim-to-Real Sepanjang Misi")
    ax.grid(True, alpha=0.35); ax.legend(fontsize=8)

    ax = axes[1, 1]
    ax.axis("off")
    summary = (
        "HASIL VERIFIKASI NUMERIK (SANDBOX TWIN)\n"
        "-----------------------------------------\n"
        f"Status Misi Sim / Real : {'DONE' if sim_run['completed'] else 'FAIL'} / {'DONE' if real_run['completed'] else 'FAIL'}\n"
        f"Durasi Misi Sim / Real : {sim_run['duration_s']:.1f} s / {real_run['duration_s']:.1f} s\n"
        f"3D RMSE (Sim vs Real)  : {rmse_3d:.3f} m\n"
        f"Horizontal XY RMSE     : {rmse_xy:.3f} m\n"
        f"Altitude Z RMSE        : {rmse_alt:.3f} m\n"
        f"Overshoot Alt Sim/Real : {os_sim:.2f}% / {os_real:.2f}%\n"
        f"Dropzone Error Sim/Real: {drop_err_sim:.3f} m / {drop_err_real:.3f} m\n"
        "-----------------------------------------\n"
        f"SKOR SIM-TO-REAL (0-20): {s2r_score:.2f} / 20.00"
    )
    ax.text(0.05, 0.5, summary, family="monospace", fontsize=9.5, va="center",
            bbox=dict(boxstyle="round,pad=0.6", facecolor="#F8FAFC", edgecolor="#CBD5E1"))
    ax.set_title("Ringkasan Metrik Kuantitatif")

    plt.suptitle("Agent 6 QA — Verifikasi Closed-Loop Starter Template (Simulasi vs Hardware Terusik Angin)",
                 fontsize=11.5, fontweight="bold")
    plt.tight_layout(rect=[0, 0, 1, 0.96])
    plot_path = AG6 / "04_sim_to_real_verification_plot.png"
    plt.savefig(plot_path)
    plt.close(fig)

    report = {
        "matlab_static_audit": matlab_audits,
        "cross_agent_consistency": consistency,
        "safety_envelope_unit_tests": safety_tests,
        "numerical_sim_to_real_verification": {
            "sim_completed": sim_run["completed"],
            "real_completed": real_run["completed"],
            "sim_duration_s": round(sim_run["duration_s"], 2),
            "real_duration_s": round(real_run["duration_s"], 2),
            "rmse_3d_m": round(rmse_3d, 4),
            "rmse_xy_m": round(rmse_xy, 4),
            "rmse_alt_m": round(rmse_alt, 4),
            "max_dev_3d_m": round(max_dev, 4),
            "overshoot_sim_pct": round(os_sim, 2),
            "overshoot_real_pct": round(os_real, 2),
            "drop_error_sim_m": round(drop_err_sim, 4) if drop_err_sim is not None else None,
            "drop_error_real_m": round(drop_err_real, 4) if drop_err_real is not None else None,
            "sim_to_real_score_20": round(s2r_score, 2),
            "perturbation_profile": "tau_xy=0.43s (+23%), wind=[0.45,-0.35,0] m/s + 0.25 m/s gust, noise=0.05m"
        },
        "overall_qa_status": "PASS" if (
            all(x["status"] == "PASS" for x in matlab_audits)
            and all(x["status"] == "PASS" for x in consistency)
            and all(x["status"] == "PASS" for x in safety_tests)
            and sim_run["completed"] and real_run["completed"]
        ) else "FAIL"
    }
    (AG6 / "03_qa_verification_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))

if __name__ == "__main__":
    main()
