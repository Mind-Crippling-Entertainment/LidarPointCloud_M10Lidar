#!/usr/bin/env python3
"""
Automatic ESP-NOW MAC address discovery & pairing for ESP32-3D-LIDAR.

Works in two ways:
  1. PlatformIO pre-build extra_script on [env:espnow-sender] and [env:espnow-receiver]
     (never attached to [env:esp32-wifi]). Automatically triggers ONLY on `upload`
     before compilation so the newly discovered peer MAC is compiled into the firmware.
  2. Standalone CLI script (invoked by VS Code tasks or from a terminal).

Behavior:
  - Uses `esptool.py --port <PORT> read_mac` to read each ESP32's MAC address.
  - 2 ESP32s plugged in: fully automatic! Reads both MACs, writes each board's MAC
    into the opposite sketch (sender.cpp <-> receiver.cpp), and compiles & uploads
    both boards to their respective COM ports.
  - 1 ESP32 plugged in: reads Board 1's MAC, writes it into the opposite sketch,
    prompts you to plug in Board 2, reads Board 2's MAC, writes it into Board 1's
    sketch, flashes Board 2 while it is connected, then prompts you to plug Board 1
    back in to flash Board 1.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

ENV_SENDER = "espnow-sender"
ENV_RECEIVER = "espnow-receiver"
ESPNOW_ENVS = (ENV_SENDER, ENV_RECEIVER)

SENDER_REL_PATH = Path("src") / "ESP32 Now" / "sender.cpp"
RECEIVER_REL_PATH = Path("src") / "ESP32 Now" / "receiver.cpp"

BROADCAST_MAC = "FF:FF:FF:FF:FF:FF"
ZERO_MAC = "00:00:00:00:00:00"

# Common USB-to-UART bridge VIDs used on ESP32 DevKits
ESP32_USB_VIDS = {
    0x10C4,  # Silicon Labs CP210x
    0x1A86,  # WCH CH340 / CH341 / CH9102
    0x0403,  # FTDI FT232
    0x303A,  # Espressif native USB JTAG/Serial
    0x067B,  # Prolific PL2303
}

ESP32_DESC_KEYWORDS = (
    "cp210",
    "ch340",
    "ch341",
    "ch910",
    "ftdi",
    "usb serial",
    "usb-serial",
    "usb to uart",
    "uart bridge",
    "jtag/serial",
    "esp32",
)

MAC_OUTPUT_RE = re.compile(
    r"(?:^|\r?\n)\s*(?:BASE\s+)?MAC:\s*([0-9a-fA-F]{2}(?::[0-9a-fA-F]{2}){5})\b"
)

SENDER_MAC_ASSIGN_RE = re.compile(
    r'(static\s+const\s+char\s*\*\s*RECEIVER_MAC_STR\s*=\s*")([0-9A-Fa-f:\-]+)("\s*;)'
)
RECEIVER_MAC_ASSIGN_RE = re.compile(
    r'(static\s+const\s+char\s*\*\s*SENDER_MAC_STR\s*=\s*")([0-9A-Fa-f:\-]+)("\s*;)'
)

SKIP_ENV_VAR = "ESPNOW_SKIP_MAC_SYNC"
DONE_ENV_VAR = "ESPNOW_MAC_SYNC_DONE"


@dataclass(frozen=True)
class EspDevice:
    port: str
    mac: str
    description: str = ""


# ---------------------------------------------------------------------------
# Helpers: MAC normalization & sketch file read/write
# ---------------------------------------------------------------------------

def normalize_mac(mac: str) -> str:
    cleaned = mac.strip().replace("-", ":").upper()
    parts = cleaned.split(":")
    if len(parts) != 6 or any(len(p) != 2 for p in parts):
        raise ValueError(f"Invalid MAC address: {mac!r}")
    for part in parts:
        int(part, 16)
    return ":".join(parts)


def is_specific_mac(mac: Optional[str]) -> bool:
    if not mac:
        return False
    try:
        norm = normalize_mac(mac)
    except ValueError:
        return False
    return norm not in (BROADCAST_MAC, ZERO_MAC)


def parse_mac_from_esptool_output(output: str) -> Optional[str]:
    match = MAC_OUTPUT_RE.search(output or "")
    if not match:
        return None
    try:
        mac = normalize_mac(match.group(1))
    except ValueError:
        return None
    if mac in (BROADCAST_MAC, ZERO_MAC):
        return None
    return mac


def _pattern_for_sketch(role: str) -> re.Pattern:
    if role == ENV_SENDER:
        return SENDER_MAC_ASSIGN_RE
    if role == ENV_RECEIVER:
        return RECEIVER_MAC_ASSIGN_RE
    raise ValueError(f"Unsupported ESP-NOW role: {role!r}")


def sketch_path_for_env(project_dir: Path, env_name: str) -> Path:
    if env_name == ENV_SENDER:
        return project_dir / SENDER_REL_PATH
    if env_name == ENV_RECEIVER:
        return project_dir / RECEIVER_REL_PATH
    raise ValueError(f"Unsupported ESP-NOW env: {env_name!r}")


def opposite_env(env_name: str) -> str:
    if env_name == ENV_SENDER:
        return ENV_RECEIVER
    if env_name == ENV_RECEIVER:
        return ENV_SENDER
    raise ValueError(f"Unsupported ESP-NOW env: {env_name!r}")


def role_label(env_name: str) -> str:
    return "SENDER" if env_name == ENV_SENDER else "RECEIVER"


def read_configured_peer_mac(project_dir: Path, env_name: str) -> Optional[str]:
    path = sketch_path_for_env(project_dir, env_name)
    if not path.is_file():
        return None
    text = path.read_text(encoding="utf-8", errors="replace")
    match = _pattern_for_sketch(env_name).search(text)
    if not match:
        return None
    try:
        return normalize_mac(match.group(2))
    except ValueError:
        return None


def write_configured_peer_mac(project_dir: Path, env_name: str, new_mac: str) -> bool:
    """
    Update RECEIVER_MAC_STR in sender.cpp or SENDER_MAC_STR in receiver.cpp.
    Preserves original line endings and returns True if the file was modified.
    """
    norm_mac = normalize_mac(new_mac)
    path = sketch_path_for_env(project_dir, env_name)
    if not path.is_file():
        raise FileNotFoundError(f"Sketch file not found: {path}")

    with open(path, "r", encoding="utf-8", newline="") as f:
        original = f.read()

    pattern = _pattern_for_sketch(env_name)
    match = pattern.search(original)
    if not match:
        raise RuntimeError(f"Could not locate MAC constant in {path}")

    current = match.group(2).strip().upper()
    if current == norm_mac:
        return False

    updated = pattern.sub(rf"\g<1>{norm_mac}\g<3>", original, count=1)
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write(updated)
    return True


# ---------------------------------------------------------------------------
# Tool discovery (PlatformIO, Python, esptool.py)
# ---------------------------------------------------------------------------

def _natural_port_sort_key(port_name: str) -> Tuple[str, int, str]:
    m = re.match(r"^([A-Za-z/_-]+?)(\d+)$", port_name)
    if m:
        return (m.group(1).upper(), int(m.group(2)), port_name)
    return (port_name.upper(), 0, port_name)


def find_pio_executable() -> Optional[str]:
    for name in ("pio", "platformio"):
        found = shutil.which(name)
        if found:
            return found

    exe_dir = Path(sys.executable).resolve().parent
    candidates = [
        exe_dir / "pio.exe",
        exe_dir / "platformio.exe",
        exe_dir / "pio",
        exe_dir / "platformio",
        Path.home() / ".platformio" / "penv" / "Scripts" / "pio.exe",
        Path.home() / ".platformio" / "penv" / "Scripts" / "platformio.exe",
        Path.home() / ".platformio" / "penv" / "bin" / "pio",
        Path.home() / ".platformio" / "penv" / "bin" / "platformio",
    ]
    for cand in candidates:
        if cand.is_file():
            return str(cand)
    return None


def find_esptool_command(esptool_dir_hint: Optional[str] = None) -> List[str]:
    """Return the command prefix to invoke esptool.py (e.g. [python, '.../esptool.py'])."""
    candidates: List[Path] = []
    if esptool_dir_hint:
        candidates.append(Path(esptool_dir_hint) / "esptool.py")
    candidates.append(
        Path.home() / ".platformio" / "packages" / "tool-esptoolpy" / "esptool.py"
    )

    for script_path in candidates:
        if script_path.is_file():
            return [sys.executable, str(script_path)]

    for exe_name in ("esptool.py", "esptool"):
        found = shutil.which(exe_name)
        if found:
            if found.lower().endswith(".py"):
                return [sys.executable, found]
            return [found]

    # Last resort: `python -m esptool`
    return [sys.executable, "-m", "esptool"]


# ---------------------------------------------------------------------------
# Serial port scanning & esptool.py read_mac
# ---------------------------------------------------------------------------

def list_candidate_serial_ports() -> List[Tuple[str, str]]:
    """
    Return [(port_device, description), ...] sorted naturally.
    Prefers known ESP32 USB-UART bridges; falls back to non-Bluetooth serial ports.
    """
    try:
        from serial.tools import list_ports  # type: ignore
    except ImportError:
        return []

    preferred: List[Tuple[str, str]] = []
    fallback: List[Tuple[str, str]] = []

    for info in list_ports.comports():
        device = getattr(info, "device", "") or ""
        desc = getattr(info, "description", "") or ""
        hwid = getattr(info, "hwid", "") or ""
        vid = getattr(info, "vid", None)

        if not device:
            continue

        # Skip Bluetooth virtual COM ports which can hang when probed
        hwid_upper = hwid.upper()
        desc_lower = desc.lower()
        if "BTHENUM" in hwid_upper or "bluetooth" in desc_lower:
            continue

        is_esp_bridge = (vid in ESP32_USB_VIDS) or any(
            kw in desc_lower for kw in ESP32_DESC_KEYWORDS
        )
        if is_esp_bridge:
            preferred.append((device, desc))
        else:
            fallback.append((device, desc))

    chosen = preferred if preferred else fallback
    chosen.sort(key=lambda item: _natural_port_sort_key(item[0]))
    return chosen


def read_mac_on_port(
    port: str,
    esptool_cmd: Sequence[str],
    timeout_sec: int = 15,
) -> Optional[str]:
    """Run `esptool.py --port <port> read_mac` and return the uppercase MAC or None."""
    cmd = list(esptool_cmd) + ["--port", port, "read_mac"]
    try:
        proc = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout_sec,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None

    combined = proc.stdout or ""
    if proc.returncode != 0:
        return None
    return parse_mac_from_esptool_output(combined)


def scan_esp32_devices(
    esptool_cmd: Sequence[str],
    log: Callable[[str], None] = print,
) -> List[EspDevice]:
    """Probe candidate serial ports with `esptool.py read_mac` and return detected ESP32s."""
    ports = list_candidate_serial_ports()
    if not ports:
        return []

    devices: List[EspDevice] = []
    for port, desc in ports:
        log(f"[ESP-NOW] Probing {port} ({desc}) via esptool.py read_mac...")
        mac = read_mac_on_port(port, esptool_cmd)
        if mac:
            log(f"[ESP-NOW]   -> Found ESP32 on {port}: MAC {mac}")
            devices.append(EspDevice(port=port, mac=mac, description=desc))
        else:
            log(f"[ESP-NOW]   -> No ESP32 response on {port} (skipping)")
    return devices


# ---------------------------------------------------------------------------
# Pairing assignment & PlatformIO upload runner
# ---------------------------------------------------------------------------

def assign_two_devices(
    devices: Sequence[EspDevice],
    active_env: str,
    existing_receiver_mac_in_sender: Optional[str],
    existing_sender_mac_in_receiver: Optional[str],
) -> Tuple[EspDevice, EspDevice]:
    """
    Given 2 detected ESP32 devices, return (sender_device, receiver_device).
    Preserves existing MAC-to-role mapping if either sketch already references one of them.
    """
    if len(devices) != 2:
        raise ValueError("assign_two_devices requires exactly 2 devices")

    d0, d1 = devices[0], devices[1]

    # Check if existing sketch configs already tell us which board is which
    if (
        is_specific_mac(existing_receiver_mac_in_sender)
        and existing_receiver_mac_in_sender == d0.mac
    ) or (
        is_specific_mac(existing_sender_mac_in_receiver)
        and existing_sender_mac_in_receiver == d1.mac
    ):
        return (d1, d0)  # d1=sender, d0=receiver

    if (
        is_specific_mac(existing_receiver_mac_in_sender)
        and existing_receiver_mac_in_sender == d1.mac
    ) or (
        is_specific_mac(existing_sender_mac_in_receiver)
        and existing_sender_mac_in_receiver == d0.mac
    ):
        return (d0, d1)  # d0=sender, d1=receiver

    # Otherwise assign first port to the active env and second port to the opposite env
    if active_env == ENV_RECEIVER:
        return (d1, d0)  # d1=sender, d0=receiver
    return (d0, d1)  # d0=sender, d1=receiver


def run_pio_upload(
    project_dir: Path,
    env_name: str,
    upload_port: Optional[str],
    pio_exe: Optional[str] = None,
    log: Callable[[str], None] = print,
) -> int:
    exe = pio_exe or find_pio_executable()
    if not exe:
        log("[ESP-NOW] ERROR: Could not locate PlatformIO CLI ('pio').")
        return 1

    cmd = [exe, "run", "-d", str(project_dir), "-e", env_name, "-t", "upload"]
    if upload_port:
        cmd.extend(["--upload-port", upload_port])

    sub_env = os.environ.copy()
    sub_env[DONE_ENV_VAR] = "1"

    log(f"\n[ESP-NOW] Compiling & uploading '{env_name}' to {upload_port or 'auto-port'}...")
    proc = subprocess.run(cmd, env=sub_env, check=False)
    return proc.returncode


def _safe_prompt(
    prompt_text: str,
    input_fn: Callable[[str], str],
    log: Callable[[str], None],
) -> Optional[str]:
    try:
        return input_fn(prompt_text)
    except EOFError:
        log("[ESP-NOW] Non-interactive terminal detected (EOF on stdin).")
        return None


def _choose_two_from_many(
    devices: Sequence[EspDevice],
    input_fn: Callable[[str], str],
    log: Callable[[str], None],
) -> Optional[Tuple[EspDevice, EspDevice]]:
    log("\n[ESP-NOW] Multiple ESP32 boards detected:")
    for idx, dev in enumerate(devices, start=1):
        log(f"  [{idx}] {dev.port}  MAC={dev.mac}  ({dev.description})")

    while True:
        s_raw = _safe_prompt("Enter number for SENDER ESP32 (or 'q' to cancel): ", input_fn, log)
        if s_raw is None or s_raw.strip().lower() == "q":
            return None
        r_raw = _safe_prompt("Enter number for RECEIVER ESP32 (or 'q' to cancel): ", input_fn, log)
        if r_raw is None or r_raw.strip().lower() == "q":
            return None
        try:
            s_idx = int(s_raw.strip()) - 1
            r_idx = int(r_raw.strip()) - 1
            if 0 <= s_idx < len(devices) and 0 <= r_idx < len(devices) and s_idx != r_idx:
                return (devices[s_idx], devices[r_idx])
        except ValueError:
            pass
        log("[ESP-NOW] Invalid selection. Please choose two different board numbers.")


# ---------------------------------------------------------------------------
# Main pairing orchestrator
# ---------------------------------------------------------------------------

@dataclass
class PairingOutcome:
    """Describes what the caller (PlatformIO hook or CLI) should upload next."""
    active_upload_port: Optional[str] = None
    followup_env: Optional[str] = None
    followup_upload_port: Optional[str] = None
    skip_active_upload: bool = False
    aborted: bool = False


def sync_espnow_pair(
    project_dir: Path,
    active_env: str,
    *,
    force_pair: bool = False,
    upload_opposite_immediately_when_single: bool = True,
    esptool_dir_hint: Optional[str] = None,
    scanner: Optional[Callable[[], List[EspDevice]]] = None,
    uploader: Optional[Callable[[str, Optional[str]], int]] = None,
    input_fn: Callable[[str], str] = input,
    log: Callable[[str], None] = print,
) -> PairingOutcome:
    """
    Core ESP-NOW MAC discovery & pairing workflow.

    - Only valid for ENV_SENDER or ENV_RECEIVER.
    - When 2 ESP32s are connected: updates both sketches automatically and returns
      the port for `active_env` plus `followup_env` + `followup_upload_port` for the
      second board.
    - When 1 ESP32 is connected: reads Board 1's MAC -> updates opposite sketch ->
      prompts for Board 2 -> reads Board 2's MAC -> updates active sketch -> flashes
      Board 2 while plugged in -> prompts to replug Board 1 -> returns Board 1's port
      so the caller compiles & uploads `active_env`.
    """
    if active_env not in ESPNOW_ENVS:
        return PairingOutcome()

    esptool_cmd = find_esptool_command(esptool_dir_hint)
    scan_fn = scanner or (lambda: scan_esp32_devices(esptool_cmd, log=log))
    upload_fn = uploader or (
        lambda env_n, port_n: run_pio_upload(project_dir, env_n, port_n, log=log)
    )

    other_env = opposite_env(active_env)
    active_file = sketch_path_for_env(project_dir, active_env)
    other_file = sketch_path_for_env(project_dir, other_env)

    log("============================================================")
    log(f"  ESP-NOW Auto MAC Pairing ({active_env})")
    log("============================================================")

    # Wait until at least one ESP32 is found (or user aborts)
    devices = scan_fn()
    while not devices:
        log("[ESP-NOW] No ESP32 detected on any serial port.")
        ans = _safe_prompt(
            "[ESP-NOW] Plug in an ESP32 and press ENTER to retry (or 'q' + ENTER to cancel): ",
            input_fn,
            log,
        )
        if ans is None or ans.strip().lower() == "q":
            return PairingOutcome(aborted=True)
        devices = scan_fn()

    # ------------------------------------------------------------------
    # CASE 1: Two (or more) ESP32s plugged in -> Automatic!
    # ------------------------------------------------------------------
    if len(devices) >= 2:
        if len(devices) == 2:
            existing_rx_in_sender = read_configured_peer_mac(project_dir, ENV_SENDER)
            existing_tx_in_receiver = read_configured_peer_mac(project_dir, ENV_RECEIVER)
            sender_dev, receiver_dev = assign_two_devices(
                devices,
                active_env,
                existing_rx_in_sender,
                existing_tx_in_receiver,
            )
            log("\n[ESP-NOW] Two ESP32s detected! Auto-pairing both boards:")
        else:
            picked = _choose_two_from_many(devices, input_fn, log)
            if picked is None:
                return PairingOutcome(aborted=True)
            sender_dev, receiver_dev = picked

        write_configured_peer_mac(project_dir, ENV_SENDER, receiver_dev.mac)
        write_configured_peer_mac(project_dir, ENV_RECEIVER, sender_dev.mac)

        log(f"  SENDER   ({sender_dev.port}): MAC {sender_dev.mac}")
        log(f"    -> sender.cpp   RECEIVER_MAC_STR = \"{receiver_dev.mac}\"")
        log(f"  RECEIVER ({receiver_dev.port}): MAC {receiver_dev.mac}")
        log(f"    -> receiver.cpp SENDER_MAC_STR   = \"{sender_dev.mac}\"")
        log("============================================================\n")

        if active_env == ENV_SENDER:
            return PairingOutcome(
                active_upload_port=sender_dev.port,
                followup_env=ENV_RECEIVER,
                followup_upload_port=receiver_dev.port,
            )
        return PairingOutcome(
            active_upload_port=receiver_dev.port,
            followup_env=ENV_SENDER,
            followup_upload_port=sender_dev.port,
        )

    # ------------------------------------------------------------------
    # CASE 2: Single ESP32 plugged in -> Guided 2-board pairing
    # ------------------------------------------------------------------
    board1 = devices[0]
    role1 = role_label(active_env)
    role2 = role_label(other_env)

    # Write Board 1's MAC into the opposite sketch right away
    write_configured_peer_mac(project_dir, other_env, board1.mac)
    log(f"\n[ESP-NOW] Board 1 ({role1}) on {board1.port}: MAC {board1.mac}")
    log(f"[ESP-NOW]   -> Saved into {other_file.name}")

    # Check if active_env already has a valid peer MAC (from an earlier pairing)
    existing_peer = read_configured_peer_mac(project_dir, active_env)
    already_paired = is_specific_mac(existing_peer) and (existing_peer != board1.mac)

    if already_paired and not force_pair:
        log(f"[ESP-NOW] {active_file.name} is already paired with peer MAC: {existing_peer}")
        ans = _safe_prompt(
            f"[ESP-NOW] Press ENTER to pair with a second ({role2}) ESP32 now, "
            f"or type 's' + ENTER to skip pairing and upload {active_env} directly: ",
            input_fn,
            log,
        )
        if ans is None:
            # Non-interactive re-flash when already paired -> just upload active_env
            return PairingOutcome(active_upload_port=board1.port)
        if ans.strip().lower() == "s":
            log(f"[ESP-NOW] Skipping second board; uploading {active_env} to {board1.port}.\n")
            return PairingOutcome(active_upload_port=board1.port)

    # Prompt user to swap to Board 2
    board2: Optional[EspDevice] = None
    while board2 is None:
        log("")
        log(f"[ESP-NOW] Unplug the {role1} ESP32 ({board1.mac}) and plug in the {role2} ESP32.")
        ans = _safe_prompt(
            f"[ESP-NOW] Press ENTER once the {role2} ESP32 is connected (or 'q' + ENTER to abort): ",
            input_fn,
            log,
        )
        if ans is None or ans.strip().lower() == "q":
            return PairingOutcome(aborted=True)

        scanned = scan_fn()
        if not scanned:
            log("[ESP-NOW] No ESP32 detected yet. Check the USB cable and try again.")
            continue

        # If the user plugged Board 2 in *without* unplugging Board 1, pick the new MAC!
        other_devs = [d for d in scanned if d.mac != board1.mac]
        if not other_devs:
            log(
                f"[ESP-NOW] Still detecting the same ESP32 ({board1.mac})! "
                f"Please plug in the second ({role2}) ESP32."
            )
            continue
        board2 = other_devs[0]

    # Write Board 2's MAC into Board 1's sketch
    write_configured_peer_mac(project_dir, active_env, board2.mac)
    log(f"\n[ESP-NOW] Board 2 ({role2}) on {board2.port}: MAC {board2.mac}")
    log(f"[ESP-NOW]   -> Saved into {active_file.name}")
    log(f"[ESP-NOW] Both sketches are now paired ({board1.mac} <-> {board2.mac})!")

    # Flash Board 2 now while it is already plugged in
    if upload_opposite_immediately_when_single:
        rc = upload_fn(other_env, board2.port)
        if rc != 0:
            log(f"[ESP-NOW] ERROR: Uploading {other_env} to {board2.port} failed (exit {rc}).")
            return PairingOutcome(aborted=True)
        log(f"[ESP-NOW] {other_env} uploaded successfully to {board2.port}!")

    # Check if Board 1 happens to still be plugged in on another port
    after_scan = scan_fn()
    board1_still_connected = next((d for d in after_scan if d.mac == board1.mac), None)
    if board1_still_connected is not None:
        log(f"[ESP-NOW] {role1} ESP32 ({board1.mac}) is already connected on {board1_still_connected.port}.")
        return PairingOutcome(active_upload_port=board1_still_connected.port)

    # Prompt user to plug Board 1 back in for its compile & upload
    while True:
        log("")
        log(f"[ESP-NOW] Now plug the {role1} ESP32 ({board1.mac}) back in.")
        ans = _safe_prompt(
            f"[ESP-NOW] Press ENTER to compile & upload {active_env} "
            f"(or 's' + ENTER to skip uploading {active_env} now): ",
            input_fn,
            log,
        )
        if ans is None or ans.strip().lower() == "s":
            return PairingOutcome(skip_active_upload=True)

        reconnected = scan_fn()
        if not reconnected:
            log("[ESP-NOW] No ESP32 detected yet. Check the USB cable and try again.")
            continue

        matched_b1 = next((d for d in reconnected if d.mac == board1.mac), None)
        if matched_b1 is not None:
            log(f"[ESP-NOW] Confirmed {role1} ESP32 ({board1.mac}) on {matched_b1.port}.")
            return PairingOutcome(active_upload_port=matched_b1.port)

        found_macs = ", ".join(f"{d.port}={d.mac}" for d in reconnected)
        log(
            f"[ESP-NOW] WARNING: Connected board ({found_macs}) does not match "
            f"{role1} MAC ({board1.mac})! Swap back to the {role1} ESP32 to avoid "
            f"overwriting the {role2} board."
        )


# ---------------------------------------------------------------------------
# PlatformIO SCons integration (pre:scripts/espnow_mac_sync.py)
# ---------------------------------------------------------------------------

def _run_platformio_hook() -> None:
    Import("env")  # type: ignore  # noqa: F821
    from SCons.Script import COMMAND_LINE_TARGETS  # type: ignore

    env_name = env["PIOENV"]  # type: ignore  # noqa: F821
    if env_name not in ESPNOW_ENVS:
        return

    # Only run when uploading firmware (never during build-only, clean, or idedata)
    if "upload" not in COMMAND_LINE_TARGETS:
        return

    if os.environ.get(SKIP_ENV_VAR) == "1" or os.environ.get(DONE_ENV_VAR) == "1":
        return

    project_dir = Path(env["PROJECT_DIR"])  # type: ignore  # noqa: F821
    esptool_dir_hint = None
    try:
        esptool_dir_hint = env.PioPlatform().get_package_dir("tool-esptoolpy")  # type: ignore  # noqa: F821
    except Exception:
        esptool_dir_hint = None

    outcome = sync_espnow_pair(
        project_dir=project_dir,
        active_env=env_name,
        force_pair=(os.environ.get("ESPNOW_FORCE_PAIR") == "1"),
        esptool_dir_hint=esptool_dir_hint,
    )

    if outcome.aborted:
        print("[ESP-NOW] Pairing cancelled; aborting upload.")
        env.Exit(1)  # type: ignore  # noqa: F821
        return

    if outcome.skip_active_upload:
        print(f"[ESP-NOW] Skipped uploading {env_name}. Sketches remain updated.")
        env.Exit(0)  # type: ignore  # noqa: F821
        return

    if outcome.active_upload_port:
        env.Replace(UPLOAD_PORT=outcome.active_upload_port)  # type: ignore  # noqa: F821
        env.Replace(MONITOR_PORT=outcome.active_upload_port)  # type: ignore  # noqa: F821

    if outcome.followup_env and outcome.followup_upload_port:
        followup_env = outcome.followup_env
        followup_port = outcome.followup_upload_port

        def _upload_second_board(source, target, env):  # noqa: ARG001
            rc = run_pio_upload(project_dir, followup_env, followup_port)
            if rc != 0:
                print(
                    f"[ESP-NOW] ERROR: Uploading {followup_env} to {followup_port} failed (exit {rc})."
                )
                env.Exit(rc)

        env.AddPostAction("upload", _upload_second_board)  # type: ignore  # noqa: F821


# ---------------------------------------------------------------------------
# Standalone CLI entry point
# ---------------------------------------------------------------------------

def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Auto-pair ESP-NOW Sender & Receiver MAC addresses via esptool.py read_mac."
    )
    parser.add_argument(
        "--project-dir",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="Path to PlatformIO project directory (default: parent of scripts/).",
    )
    parser.add_argument(
        "--env",
        choices=ESPNOW_ENVS,
        default=ENV_SENDER,
        help="Starting ESP-NOW PlatformIO environment (default: espnow-sender).",
    )
    parser.add_argument(
        "--force-pair",
        action="store_true",
        help="Always prompt for the second ESP32 even if a peer MAC is already configured.",
    )
    parser.add_argument(
        "--no-upload",
        action="store_true",
        help="Only read MACs and patch sender.cpp / receiver.cpp without running pio upload.",
    )
    args = parser.parse_args(argv)

    outcome = sync_espnow_pair(
        project_dir=args.project_dir,
        active_env=args.env,
        force_pair=args.force_pair,
        upload_opposite_immediately_when_single=(not args.no_upload),
    )

    if outcome.aborted:
        return 1

    if args.no_upload:
        return 0

    if not outcome.skip_active_upload:
        rc = run_pio_upload(args.project_dir, args.env, outcome.active_upload_port)
        if rc != 0:
            return rc

    if outcome.followup_env and outcome.followup_upload_port:
        rc = run_pio_upload(
            args.project_dir,
            outcome.followup_env,
            outcome.followup_upload_port,
        )
        if rc != 0:
            return rc

    return 0


if __name__ == "__main__":
    sys.exit(main())
elif "SCons" in sys.modules or "Import" in globals():
    _run_platformio_hook()
