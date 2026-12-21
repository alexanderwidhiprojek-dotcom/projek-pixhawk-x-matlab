#!/usr/bin/env python3
"""
[FIELD EXECUTION KIT] Auditor Code Freeze & Anti-Tampering SHA-256
Penggunaan:
  1) Panitia membuat baseline hash resmi Area Terkunci:
       python3 03a_verify_code_freeze_sha256.py --init-baseline <folder_template>
  2) Saat Code Freeze Hari 1 (kunci kode tim):
       python3 03a_verify_code_freeze_sha256.py --freeze-team "Tim_01" <folder_tim>
  3) Saat Bench-Test & sebelum terbang Hari 2 (verifikasi 1:1 & anti-tampering):
       python3 03a_verify_code_freeze_sha256.py --verify-team "Tim_01" <folder_tim>
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path

STRICT_LOCKED_FILES = [
    "lock_safety_envelope.m",
    "lock_mavlink_interface.m",
    "run_competition_flight.m",
]
CONFIG_FILE = "config_competition_params.m"
STUDENT_FILE = "student_mission_controller.m"
MANIFEST_FILE = Path(__file__).resolve().parent / "official_code_freeze_manifest.json"

def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()

def sha256_file_normalized(path: Path) -> str:
    # Normalisasi CRLF -> LF agar tidak gagal hash lintas Windows/Linux
    text = path.read_text(encoding="utf-8").replace("\r\n", "\n")
    return sha256_bytes(text.encode("utf-8"))

def sha256_config_excluding_port(path: Path) -> str:
    # Mengizinkan tim hanya mengubah hw_connection_type & hw_serial_port saat bench-test
    lines = path.read_text(encoding="utf-8").replace("\r\n", "\n").splitlines()
    filtered = []
    for ln in lines:
        s = ln.strip()
        if s.startswith("cfg.hw_serial_port") or s.startswith("cfg.hw_connection_type"):
            filtered.append("<ALLOWED_PORT_CONFIG>")
        else:
            filtered.append(ln)
    return sha256_bytes("\n".join(filtered).encode("utf-8"))

def load_manifest() -> dict:
    if MANIFEST_FILE.exists():
        return json.loads(MANIFEST_FILE.read_text(encoding="utf-8"))
    return {"locked_baseline": {}, "teams": {}}

def save_manifest(data: dict) -> None:
    MANIFEST_FILE.write_text(json.dumps(data, indent=2), encoding="utf-8")

def init_baseline(folder: Path) -> int:
    data = load_manifest()
    locked = {}
    for fname in STRICT_LOCKED_FILES:
        p = folder / fname
        if not p.exists():
            print(f"[ERROR] File terkunci tidak ditemukan: {p}")
            return 1
        locked[fname] = sha256_file_normalized(p)
    cfg_p = folder / CONFIG_FILE
    if not cfg_p.exists():
        print(f"[ERROR] File config tidak ditemukan: {cfg_p}")
        return 1
    locked[CONFIG_FILE + " (safety_only)"] = sha256_config_excluding_port(cfg_p)
    data["locked_baseline"] = locked
    save_manifest(data)
    print(f"[OK] Baseline hash Area Terkunci disimpan ke: {MANIFEST_FILE.name}")
    for k, v in locked.items():
        print(f"     {k:40s} : {v[:16]}...")
    return 0

def audit_locked_area(folder: Path, baseline: dict) -> list:
    errors = []
    for fname in STRICT_LOCKED_FILES:
        p = folder / fname
        if not p.exists():
            errors.append(f"HILANG: {fname}")
        elif sha256_file_normalized(p) != baseline.get(fname):
            errors.append(f"MODIFIKASI ILEGAL (DISKUALIFIKASI): {fname}")
    cfg_p = folder / CONFIG_FILE
    key_cfg = CONFIG_FILE + " (safety_only)"
    if not cfg_p.exists():
        errors.append(f"HILANG: {CONFIG_FILE}")
    elif sha256_config_excluding_port(cfg_p) != baseline.get(key_cfg):
        errors.append(f"MODIFIKASI PARAMETER SAFETY ILEGAL: {CONFIG_FILE}")
    return errors

def freeze_team(team_name: str, folder: Path) -> int:
    data = load_manifest()
    if not data.get("locked_baseline"):
        print("[ERROR] Jalankan --init-baseline terlebih dahulu!")
        return 1
    errs = audit_locked_area(folder, data["locked_baseline"])
    if errs:
        print(f"[REJECTED — {team_name}] Pelanggaran integritas Area Terkunci:")
        for e in errs:
            print("   -", e)
        return 2
    stu_p = folder / STUDENT_FILE
    if not stu_p.exists():
        print(f"[ERROR] File peserta tidak ditemukan: {stu_p}")
        return 1
    stu_hash = sha256_file_normalized(stu_p)
    data["teams"][team_name] = {
        "student_controller_sha256": stu_hash,
        "short_id": stu_hash[:8].upper(),
    }
    save_manifest(data)
    print(f"[CODE FREEZE OK] {team_name} | Short Hash: {stu_hash[:8].upper()} | Full: {stu_hash}")
    return 0

def verify_team(team_name: str, folder: Path) -> int:
    data = load_manifest()
    if team_name not in data.get("teams", {}):
        print(f"[ERROR] Tim '{team_name}' belum terdaftar di Code Freeze Hari 1!")
        return 1
    errs = audit_locked_area(folder, data["locked_baseline"])
    stu_p = folder / STUDENT_FILE
    expected = data["teams"][team_name]["student_controller_sha256"]
    if not stu_p.exists():
        errs.append(f"HILANG: {STUDENT_FILE}")
    else:
        actual = sha256_file_normalized(stu_p)
        if actual != expected:
            errs.append(f"KODE PESERTA BERUBAH PASCA-FREEZE (Expected {expected[:8]}, Got {actual[:8]})")
    if errs:
        print(f"[VERIFICATION FAIL — {team_name}]")
        for e in errs:
            print("   -", e)
        return 2
    print(f"[VERIFICATION PASS — {team_name}] Area Terkunci UTUH & Kode Peserta 1:1 IDENTIK ({expected[:8].upper()}).")
    return 0

def main():
    parser = argparse.ArgumentParser(description="Auditor Code Freeze SHA-256")
    parser.add_argument("--init-baseline", metavar="DIR", help="Inisialisasi hash baseline Area Terkunci")
    parser.add_argument("--freeze-team", nargs=2, metavar=("TEAM", "DIR"), help="Kunci kode tim saat Hari 1")
    parser.add_argument("--verify-team", nargs=2, metavar=("TEAM", "DIR"), help="Verifikasi 1:1 saat Hari 2")
    args = parser.parse_args()

    if args.init_baseline:
        sys.exit(init_baseline(Path(args.init_baseline)))
    elif args.freeze_team:
        sys.exit(freeze_team(args.freeze_team[0], Path(args.freeze_team[1])))
    elif args.verify_team:
        sys.exit(verify_team(args.verify_team[0], Path(args.verify_team[1])))
    else:
        parser.print_help()
        sys.exit(1)

if __name__ == "__main__":
    main()
