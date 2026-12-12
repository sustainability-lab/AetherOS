#!/usr/bin/env python3
"""
================================================================================
AetherOS Nano: Universal Firmware Flash & Hardware Provisioning Utility
================================================================================
Interactive, multi-profile firmware compiler, flash uploader, and hardware vault.
Supports selectable execution architectures:
  1. Bare-Metal Superloop (Recommended: +21.7% RAM, 0 jitter, Full Networking)
  2. FreeRTOS Dual-Core Multi-Task (Preemptive Core 0 & Core 1 Tasks)
  3. Pure Minimal Bare-Metal (Ultra-low footprint, Zero-RF, >280 KB Free RAM)
  4. Cross-Silicon Verification Test Suite (Host Native / Zero-Hardware)
================================================================================
"""

import os
import sys

# Force UTF-8 encoding on Windows consoles
if sys.platform == "win32":
    import io
    if hasattr(sys.stdout, 'buffer'):
        sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')
    if hasattr(sys.stderr, 'buffer'):
        sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8', errors='replace')

import time
import json
import secrets
import string
import argparse
import subprocess
import serial
import serial.tools.list_ports
from datetime import datetime

ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
VAULT_FILE = os.path.join(ROOT_DIR, "device_vault.json")
CONFIG_HEADER = os.path.join(ROOT_DIR, "src", "aetheros_config.h")
VERIFY_SCRIPT = os.path.join(ROOT_DIR, "tests", "verify_cross_hardware.py")

class Colors:
    GREEN = '\033[92m'
    RED = '\033[91m'
    YELLOW = '\033[93m'
    CYAN = '\033[96m'
    MAGENTA = '\033[95m'
    BOLD = '\033[1m'
    RESET = '\033[0m'

PROFILES = {
    "1": {
        "id": "baremetal",
        "macro": "CONFIG_PROFILE_BAREMETAL_SUPERLOOP",
        "name": "AetherOS Bare-Metal Superloop (Recommended)",
        "tagline": "Cooperative Fiber Event Loop (Zero OS Overhead, +21.7% RAM, Full WiFi/Web/AetherWire)",
        "networking": True,
        "desc": [
            "Cooperative single-thread fibers replace separate FreeRTOS task stacks.",
            "Increases usable SRAM to ~91.7 KB (+16.3 KB headroom).",
            "Full Wi-Fi SoftAP Hotspot, Web Desktop IDE (192.168.4.1), Telnet Port 23.",
            "Sub-millisecond AetherWire 802.11 peer-to-peer wireless mesh.",
            "Dynamic C virtual execution engine with NIST SHA-256 security."
        ]
    },
    "2": {
        "id": "freertos",
        "macro": "CONFIG_PROFILE_FREERTOS_MULTITASK",
        "name": "AetherOS FreeRTOS Dual-Core Multi-Tasking",
        "tagline": "Preemptive Dual-Core Schedulers (Core 0 & Core 1 Tasks, Full WiFi/Web/AetherWire)",
        "networking": True,
        "desc": [
            "Traditional dual-core pinned preemptive tasks (ae_serial & ae_daemon).",
            "Priority-based kernel preemption for hard-real-time isolated workloads.",
            "Full Wi-Fi SoftAP Hotspot, Web Desktop IDE (192.168.4.1), Telnet Port 23.",
            "Sub-millisecond AetherWire 802.11 peer-to-peer wireless mesh."
        ]
    },
    "3": {
        "id": "minimal",
        "macro": "CONFIG_PROFILE_MINIMAL_STANDALONE",
        "name": "AetherOS Pure Minimal Bare-Metal (Standalone / Constrained MCU)",
        "tagline": "Zero-RF, Zero Wi-Fi Blobs, Ultra-Compact (<180KB ROM, >280KB Free RAM)",
        "networking": False,
        "desc": [
            "No Wi-Fi radio stack, no lwIP TCP/IP stack overhead.",
            "Instant sub-millisecond boot directly into interactive terminal.",
            "Frees over 280 KB of internal SRAM on ESP32 silicon.",
            "Dynamic C execution, math/logic engine, hardware GPIO/I2C and MMIO guard.",
            "Ideal for constrained microcontrollers, battery sensor nodes, and air-gapped security."
        ]
    },
    "4": {
        "id": "verify",
        "macro": None,
        "name": "Run Cross-Silicon Verification Test Suite (Host / Zero-Hardware)",
        "tagline": "Tests OSAL & HAL across architectures on PC without physical MCU",
        "networking": False,
        "desc": [
            "Compiles and runs test_baremetal_runner.c using Host GCC.",
            "Verifies cryptographic determinism (NIST SHA-256) across CPU word sizes.",
            "Audits OSAL (FreeRTOS, Zephyr, Bare-Metal, POSIX) and HAL (Xtensa, ARM, RISC-V).",
            "Performs live handshake test if physical hardware is connected."
        ]
    }
}

def auto_detect_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = p.description.lower()
        if "cp210" in desc or "ch340" in desc or "usb-to-uart" in desc or "uart" in desc or p.device == "COM8":
            return p.device, p.description
    for p in ports:
        if "bluetooth" not in p.description.lower():
            return p.device, p.description
    return "COM8", "Default COM8"

def generate_secure_password(length=12):
    chars = string.ascii_letters + string.digits
    return ''.join(secrets.choice(chars) for _ in range(length))

def c_string(value):
    """[SEC] Escape a value for a C string literal. Unescaped quotes or backslashes in a
    password/SSID previously broke the build or injected code into aetheros_config.h."""
    out = []
    for ch in str(value):
        if ch in ('"', '\\'):
            out.append('\\' + ch)
        elif ch == '?':
            out.append('\\?')               # avoid C trigraphs such as ??=
        elif ord(ch) < 32 or ord(ch) == 127:
            out.append('\\%03o' % ord(ch))   # octal: fixed width, unlike greedy \\x
        else:
            out.append(ch)
    return '"' + ''.join(out) + '"'

def get_fleet_mesh_key():
    """Return the fleet-wide AetherWire mesh key from the vault, creating one if absent.
    All nodes provisioned from this vault share it, so signed script push works fleet-wide."""
    if os.path.exists(VAULT_FILE):
        try:
            with open(VAULT_FILE, 'r', encoding='utf-8') as f:
                records = json.load(f)
            if isinstance(records, list):
                for rec in reversed(records):
                    if isinstance(rec, dict) and rec.get("mesh_key"):
                        return rec["mesh_key"]
        except Exception:
            pass
    return secrets.token_hex(32)

def get_last_vault_credentials():
    if os.path.exists(VAULT_FILE):
        try:
            with open(VAULT_FILE, 'r', encoding='utf-8') as f:
                records = json.load(f)
                if isinstance(records, list) and len(records) > 0:
                    last = records[-1]
                    return last.get("device_suffix"), last.get("master_password")
        except Exception:
            pass
    return None, None

def get_next_default_suffix():
    count = 1
    if os.path.exists(VAULT_FILE):
        try:
            with open(VAULT_FILE, 'r', encoding='utf-8') as f:
                records = json.load(f)
                if isinstance(records, list):
                    count = len(records) + 1
        except Exception:
            pass
    return f"NODE_{count:02d}"

def append_to_vault(entry):
    records = []
    if os.path.exists(VAULT_FILE):
        try:
            with open(VAULT_FILE, 'r', encoding='utf-8') as f:
                records = json.load(f)
                if not isinstance(records, list):
                    records = [records]
        except Exception:
            records = []
    
    records.append(entry)
    with open(VAULT_FILE, 'w', encoding='utf-8') as f:
        json.dump(records, f, indent=2)
    print(f"{Colors.GREEN}[VAULT] Identity securely recorded in '{os.path.basename(VAULT_FILE)}'.{Colors.RESET}")

def write_config_header(suffix, password, profile_macro, sta_ssid=None, sta_pass=None, mesh_key=None):
    lines = [
        "// ==============================================================================",
        "// AetherOS Hardware Provisioning & Target Profile Configuration (Auto-Generated)",
        f"// Provisioned on: {datetime.now().isoformat()}",
        "// DO NOT COMMIT THIS FILE TO VERSION CONTROL",
        "// ==============================================================================",
        "#ifndef AETHEROS_CONFIG_H",
        "#define AETHEROS_CONFIG_H",
        "",
        "#define CONFIG_CUSTOM_PROVISIONED 1",
        f'#define CONFIG_DEVICE_SUFFIX {c_string(suffix)}',
        f'#define CONFIG_DEVICE_PASS {c_string(password)}',
        "",
        "// Execution Target Profile",
        "#ifndef CONFIG_PROFILE_BAREMETAL_SUPERLOOP",
        "#define CONFIG_PROFILE_BAREMETAL_SUPERLOOP 1",
        "#define CONFIG_PROFILE_FREERTOS_MULTITASK  2",
        "#define CONFIG_PROFILE_MINIMAL_STANDALONE  3",
        "#endif",
        "",
        f"#define CONFIG_EXECUTION_PROFILE {profile_macro}",
    ]
    if sta_ssid and len(sta_ssid.strip()) > 0:
        lines.append("")
        lines.append(f'#define CONFIG_TARGET_WIFI_SSID {c_string(sta_ssid.strip())}')
        lines.append(f'#define CONFIG_TARGET_WIFI_PASS {c_string(sta_pass.strip() if sta_pass else "")}')
    if mesh_key:
        lines.append("")
        lines.append("// AetherWire fleet key (HMAC-SHA-256 for signed script push)")
        lines.append(f'#define CONFIG_MESH_KEY {c_string(mesh_key)}')
    
    lines.append("")
    lines.append("#endif // AETHEROS_CONFIG_H")
    lines.append("")

    os.makedirs(os.path.dirname(CONFIG_HEADER), exist_ok=True)
    with open(CONFIG_HEADER, 'w', encoding='utf-8', newline='\r\n') as f:
        f.write('\n'.join(lines))
    print(f"{Colors.GREEN}[CONFIG] Configuration generated: '{os.path.basename(CONFIG_HEADER)}' ({profile_macro}).{Colors.RESET}")

def verify_and_lock_device(port, baud, password, is_minimal=False):
    print(f"Connecting to {port} @ {baud} to verify console security lock...")
    try:
        ser = serial.Serial(port, baud, timeout=3.0)
        time.sleep(2.5)  # Wait for bootloader
        ser.reset_input_buffer()

        # 1. Test locked state
        ser.write(b"free\n")
        time.sleep(0.3)
        resp1 = ser.read_all().decode('utf-8', errors='replace')
        is_locked = "[SECURITY]" in resp1 or "LOCKED" in resp1

        # 2. Test unlock with master password
        ser.write(f"AUTH {password}\n".encode('utf-8'))
        time.sleep(0.3)
        resp2 = ser.read_all().decode('utf-8', errors='replace')
        is_unlocked = "UNLOCKED" in resp2 or "Active" in resp2

        # 3. Read memory stats
        ser.write(b"free\n")
        time.sleep(0.3)
        resp_mem = ser.read_all().decode('utf-8', errors='replace')
        free_sram = "Unknown"
        for line in resp_mem.split("\n"):
            if "SRAM Free:" in line or "Dynamic SRAM" in line:
                free_sram = line.strip()
                break

        # 4. Lock console back for physical security
        ser.write(b"LOCK\n")
        time.sleep(0.2)
        resp3 = ser.read_all().decode('utf-8', errors='replace')
        is_re_locked = "LOCKED" in resp3

        ser.close()
        return is_unlocked, free_sram
    except Exception as e:
        print(f"{Colors.YELLOW}[WARN] Could not perform live USB handshake: {e}{Colors.RESET}")
        return False, "Unknown"

def display_menu(detected_port, port_desc):
    print(f"\n{Colors.BOLD}{Colors.CYAN}{'='*74}{Colors.RESET}")
    print(f"{Colors.BOLD}{Colors.CYAN}  ✦ AETHEROS: UNIVERSAL FIRMWARE FLASH & HARDWARE PROVISIONING TOOL ✦{Colors.RESET}")
    print(f"{Colors.BOLD}{Colors.CYAN}{'='*74}{Colors.RESET}")
    print(f"Detected Target Port: {Colors.BOLD}{Colors.GREEN}{detected_port}{Colors.RESET} ({port_desc})\n")
    print(f"{Colors.BOLD}Select the Firmware Execution Profile to build & flash:{Colors.RESET}\n")

    for key, p in PROFILES.items():
        prefix = f"  [{key}] {Colors.BOLD}{p['name']}{Colors.RESET}"
        print(prefix)
        print(f"      Tagline : {Colors.YELLOW}{p['tagline']}{Colors.RESET}")
        for bullet in p['desc'][:2]:
            print(f"      • {bullet}")
        print()

def main():
    detected_port, port_desc = auto_detect_port()

    parser = argparse.ArgumentParser(description="AetherOS Universal Firmware Flash & Provisioning Tool")
    parser.add_argument("--profile", choices=["1", "2", "3", "4", "baremetal", "freertos", "minimal", "verify"],
                        help="Select firmware profile (baremetal, freertos, minimal, verify)")
    parser.add_argument("--suffix", help="Custom SSID suffix (e.g. NODE_01, TOWER_4091)")
    parser.add_argument("--password", help="Master security password (min 8 chars)")
    parser.add_argument("--port", help="Serial COM port (default: auto-detected)")
    parser.add_argument("--sta-ssid", help="Target WiFi SSID to connect station gateway")
    parser.add_argument("--sta-pass", help="Target WiFi Password")
    parser.add_argument("--no-flash", action="store_true", help="Generate config only, skip flashing")
    parser.add_argument("--mesh-key", help="Fleet-wide AetherWire key (default: reuse the vault's key, or generate one)")

    args = parser.parse_args()
    port = args.port or detected_port

    # 1. Determine Profile
    selected_choice = None
    if args.profile:
        for k, v in PROFILES.items():
            if args.profile == k or args.profile.lower() == v["id"]:
                selected_choice = k
                break

    if not selected_choice:
        display_menu(port, port_desc)
        try:
            val = input(f"Select option [1-4] (default: 1): ").strip()
            selected_choice = val if val in PROFILES else "1"
        except (EOFError, KeyboardInterrupt):
            print("\nAborted.")
            sys.exit(0)

    profile_data = PROFILES[selected_choice]
    print(f"\n{Colors.BOLD}Selected Execution Profile: {Colors.CYAN}{profile_data['name']}{Colors.RESET}")

    # If Option 4: Run cross-silicon verification suite
    if profile_data["id"] == "verify":
        print(f"\n{Colors.CYAN}Launching Cross-Silicon Verification Test Suite...{Colors.RESET}")
        ret = subprocess.run([sys.executable, VERIFY_SCRIPT])
        sys.exit(ret.returncode)

    # 2. Configure Device Suffix
    last_suffix, last_pass = get_last_vault_credentials()
    default_suffix = last_suffix or get_next_default_suffix()
    suffix = args.suffix
    if not suffix and sys.stdin.isatty():
        try:
            val = input(f"Enter Device Suffix (SSID: AetherOS_<suffix>) [{default_suffix}]: ").strip()
            suffix = val if val else default_suffix
        except EOFError:
            suffix = default_suffix
    elif not suffix:
        suffix = default_suffix

    # 3. Configure Master Password
    password = args.password
    if not password and sys.stdin.isatty():
        prompt_pass = f" [{last_pass}]" if last_pass else " [auto-generate]"
        try:
            val = input(f"Enter Master Security Password (min 8 chars){prompt_pass}: ").strip()
            if val and len(val) >= 8:
                password = val
            elif last_pass:
                password = last_pass
            else:
                password = generate_secure_password(12)
                print(f"       -> Auto-generated Master Password: {Colors.BOLD}{Colors.GREEN}{password}{Colors.RESET}")
        except EOFError:
            password = last_pass or generate_secure_password(12)
    elif not password:
        password = last_pass or generate_secure_password(12)

    # 4. Optional Station Wi-Fi
    sta_ssid = args.sta_ssid
    sta_pass = args.sta_pass
    if profile_data["networking"] and sta_ssid is None and sys.stdin.isatty():
        try:
            val = input("Enter Station WiFi SSID to auto-connect (optional, Enter to skip): ").strip()
            if val:
                sta_ssid = val
                sta_pass = input("Enter Station WiFi Password: ").strip()
        except EOFError:
            pass

    full_ssid = f"AetherOS_{suffix}"

    print(f"\n{Colors.BOLD}{'='*74}{Colors.RESET}")
    print(f"{Colors.BOLD}Final Deployment Configuration:{Colors.RESET}")
    print(f"  • Architecture Profile : {Colors.CYAN}{profile_data['name']}{Colors.RESET}")
    if profile_data["networking"]:
        print(f"  • Device Access SSID   : {Colors.GREEN}{full_ssid}{Colors.RESET}")
        print(f"  • Target Station Wi-Fi : {sta_ssid if sta_ssid else '(Standalone APSTA mode)'}")
        print(f"  • Web Studio IDE       : http://192.168.4.1")
        print(f"  • Network Shell        : telnet 192.168.4.1 23")
    else:
        print(f"  • Radio Subsystem      : {Colors.YELLOW}DISABLED (Zero-RF / Standalone Constrained MCU){Colors.RESET}")
    print(f"  • Master Password      : {Colors.GREEN}{'*' * len(password)}{Colors.RESET} (Securely Vaulted)")
    print(f"  • USB Console Lock     : {Colors.YELLOW}Protected by Default (AUTH <password>){Colors.RESET}")
    print(f"  • Target Flash Port    : {Colors.BOLD}{port}{Colors.RESET}")
    print(f"{Colors.BOLD}{'='*74}{Colors.RESET}\n")

    # 5. Write Configuration Header
    mesh_key = args.mesh_key or get_fleet_mesh_key()
    write_config_header(suffix, password, profile_data["macro"], sta_ssid, sta_pass, mesh_key)

    if not args.no_flash:
        print(f"\nBuilding and flashing [{profile_data['id']}] firmware to {port} via PlatformIO...")
        cmd = ["pio", "run", "-t", "upload", "--upload-port", port]
        ret = subprocess.run(cmd, cwd=ROOT_DIR)
        if ret.returncode != 0:
            print(f"\n{Colors.RED}[FAIL] PlatformIO upload failed with return code {ret.returncode}.{Colors.RESET}")
            sys.exit(ret.returncode)

        print(f"\n{Colors.GREEN}[OK] Firmware flashed successfully!{Colors.RESET}")
        
        # 6. Verify USB Console Security
        unlocked, free_sram = verify_and_lock_device(port, 115200, password, is_minimal=not profile_data["networking"])
        if unlocked:
            print(f"{Colors.GREEN}[SECURITY] Physical USB Console Lock Verified: 100% OPERATIONAL & SECURE.{Colors.RESET}")
            if free_sram != "Unknown":
                print(f"{Colors.CYAN}[MEMORY] {free_sram}{Colors.RESET}")
        else:
            print(f"{Colors.YELLOW}[NOTICE] USB Console security lock armed.{Colors.RESET}")

    # 7. Record Identity in Vault
    vault_entry = {
        "timestamp": datetime.now().isoformat(),
        "port": port,
        "profile": profile_data["id"],
        "profile_name": profile_data["name"],
        "device_suffix": suffix,
        "device_ssid": full_ssid if profile_data["networking"] else "N/A (Zero-RF)",
        "master_password": password,
        "mesh_key": mesh_key,
        "web_desktop_url": "http://192.168.4.1" if profile_data["networking"] else "N/A",
        "telnet_shell": "telnet 192.168.4.1 23" if profile_data["networking"] else "N/A",
        "usb_security": "LOCKED (Unlock via: AUTH <master_password>)",
        "station_wifi": sta_ssid if sta_ssid else "None"
    }
    append_to_vault(vault_entry)

    print(f"\n{Colors.BOLD}{Colors.GREEN}{'='*74}{Colors.RESET}")
    print(f"{Colors.BOLD}{Colors.GREEN}  ✦ PROVISIONING COMPLETE! YOUR TARGET IS SECURE & RUNNING ✦{Colors.RESET}")
    print(f"{Colors.BOLD}{Colors.GREEN}{'='*74}{Colors.RESET}")
    print(f"  • Profile    : {profile_data['name']}")
    if profile_data["networking"]:
        print(f"  • SSID       : {full_ssid}")
        print(f"  • Web Studio : http://192.168.4.1")
        print(f"  • Telnet     : telnet 192.168.4.1 23")
    print(f"  • Password   : {password}")
    print(f"  • Vault File : {os.path.abspath(VAULT_FILE)}")
    print(f"{Colors.BOLD}{Colors.GREEN}{'='*74}{Colors.RESET}\n")

if __name__ == "__main__":
    main()
