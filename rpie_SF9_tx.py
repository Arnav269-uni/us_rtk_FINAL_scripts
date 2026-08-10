"""
RPIE_RTK_TK_V2.2_SF9V2.py  --  Raspberry Pi Headless Service for RTK Base Station (v2.2 SF9 Build)
ITERATION: RTK_LORA_ITERATION / v2.2 RPi Service Build (SF9 Tuned)
──────────────────────────────────────────────────────────────────────────────────
Runs automatically on Raspberry Pi boot as a headless background service (systemd).

Features integrated from RTK_Lora_TX_v2.2.py:
1. SEQ-ID EMBEDDING: 2-digit decimal epoch sequence counter (00-31) stamped as the
   first 2 characters of every LoRa packet payload (e.g. "1074:03abcdef...").
2. EQUAL-SPLIT FRAGMENTATION: Split MSM4 messages (1074, 1094, 1124) are divided into equal halves.
3. SF9 AIRTIME TUNING:
   - PARAMETER: 9,9,1,12 (SF9 / BW500kHz / CR1 / Preamble12)
   - DUPLICATE_FRAGMENTS: False (Single transmission of split fragments [frag1, frag2]
     to keep total epoch airtime ~1.55s, safely within the 0.5Hz / 2.0s epoch budget).
   - SEND_TIMEOUT: 2.0s (Ensures safe timeout margin for SF9 airtime).
4. TX RETRY: 1 retry attempt for AT+SEND commands if +OK is missed.
5. INTER-MESSAGE GAP: 30ms spacing between different RTCM messages.

Execution & RGB LED Sequence (BCM Pinout: RED=17, GREEN=27, BLUE=22):
──────────────────────────────────────────────────────────────────────────────────
1. BOOT / STARTUP:
   - Yellow blinking light for 5 seconds upon script start.
2. PORT CHECK & AUTO-CONFIG:
   - Auto-configures GNSS Base (forces 115200 baud, enables 1005/1074/1094/1124, disables NMEA/GLONASS/MSM7).
   - Auto-configures LoRa Radio (915MHz, SF9/BW500kHz/CR1/Preamble12, Network 5, Address 100).
   - If COM ports are missing or inaccessible, constant solid RED light turns ON and script halts.
3. SURVEY-IN (60s):
   - White blinking light while Base Survey-In is in progress.
   - Monitors NAV-SVIN status via check_survey() until valid=1.
4. SURVEY CONVERGED:
   - Constant solid GREEN light for 5 seconds (coded with time.sleep(5)).
5. RTCM LORA BROADCAST:
   - Blue blinking light during active LoRa RTCM3 broadcasting.
   - Incomplete Epoch Guard: Counts every incomplete epoch flush. If incomplete
     counter exceeds 5 (> 5), Blue blinking stops and constant solid RED light turns ON.

Install dependencies:
    pip install pyserial pyrtcm pyubx2 RPi.GPIO
"""

import sys
import os
import time
import queue
import threading
import logging
from serial import Serial, SerialException
from pyrtcm import RTCMReader
from pyubx2 import UBXMessage, UBXReader, POLL

# Configure logging
logging.basicConfig(level=logging.ERROR, format="%(name)s: %(message)s")

# ==================== HARDCODED CONFIGURATION ====================
# Default Linux serial port assignments for Raspberry Pi
DEFAULT_GNSS_PORT = "/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00"
DEFAULT_LORA_PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"

GNSS_PORT_FALLBACKS = [
    DEFAULT_GNSS_PORT,
    "/dev/ttyACM0",
    "/dev/ttyACM1",
    "/dev/ttyUSB0",
    "COM4",
    "COM3",
]

LORA_PORT_FALLBACKS = [
    DEFAULT_LORA_PORT,
    "/dev/ttyUSB0",
    "/dev/ttyUSB1",
    "/dev/ttyUSB2",
    "/dev/ttyACM0",
    "COM5",
    "COM6",
]

GNSS_BAUD = 115200               # Base Station Baud Rate
LORA_BAUD = 115200               # RYLR998 LoRa Baud Rate
LORA_ADDR = 100                  # TX Base Station LoRa Address
NETWORK_ID = 5                   # LoRa Mesh Network ID
BAND_HZ = 915000000              # 915 MHz Frequency
LORA_PARAM = "9,9,1,12"          # SF9 / BW500kHz / CR1 / Preamble12
GNSS_RATE_HZ = 0.5               # 0.5 Hz Navigation Rate (2.0s epoch budget)

SURVEY_DURATION_S = 60           # Survey-In duration (seconds)
SURVEY_POLL_INTERVAL_S = 3       # Poll interval for NAV-SVIN status (seconds)

SEND_TIMEOUT = 2.0               # LoRa wait for +OK timeout (seconds, adjusted for SF9 airtime)
DUPLICATE_FRAGMENTS = False      # Disabled for SF9 to fit epoch airtime within 2.0s window
INTER_CHUNK_GAP_S = 0.02         # 20ms gap between fragments of same message
INTER_MESSAGE_GAP_S = 0.03       # 30ms gap between different RTCM messages
INTER_DUPLICATE_GAP_S = 0.04     # 40ms gap between duplicate resends of same fragment
MAX_HEX_CHARS = 231              # Max hex chars per AT+SEND chunk with 2-char seq prefix
QUEUE_MAXSIZE = 24               # Message buffer queue size
INCOMPLETE_EPOCH_LIMIT = 5       # Max incomplete epochs before error (> 5)

# RTCM message filter (GPS + Galileo + BeiDou MSM4)
KEEP_TYPES = {1005, 1074, 1094, 1124}
EPOCH_COMPLETE = {1005, 1074, 1094, 1124}

# ==================== RGB STATUS LED CONFIGURATION ====================
PIN_RED = 17                     # Red LED GPIO
PIN_GREEN = 27                   # Green LED GPIO
PIN_BLUE = 22                    # Blue LED GPIO
LED_COMMON_ANODE = False         # Set to True if using Common Anode LED module

try:
    import RPi.GPIO as GPIO
    RPI_GPIO_AVAILABLE = True
except (ImportError, RuntimeError):
    RPI_GPIO_AVAILABLE = False


class RGBStatusLed:
    """
    Threaded non-blocking RGB LED status controller for Raspberry Pi.
    - Startup (5s): Yellow blinking (R+G)
    - Port Error / Crash / Incomplete epoch > 5: Red solid (R)
    - Survey active: White blinking (R+G+B)
    - Survey converged (5s): Green solid (G)
    - LoRa transmitting: Blue blinking (B)
    - Clean exit: All LEDs OFF
    """
    STATE_OFF = "OFF"
    STATE_STARTUP_YELLOW = "STARTUP_YELLOW"   # Yellow blinking
    STATE_SURVEY_WHITE = "SURVEY_WHITE"       # White blinking
    STATE_GREEN_SOLID = "GREEN_SOLID"         # Green solid ON
    STATE_TRANSMIT_BLUE = "TRANSMIT_BLUE"     # Blue blinking
    STATE_RED_SOLID = "RED_SOLID"             # Red solid ON (Error)

    def __init__(self, pin_r=PIN_RED, pin_g=PIN_GREEN, pin_b=PIN_BLUE, common_anode=LED_COMMON_ANODE):
        self.pin_r = pin_r
        self.pin_g = pin_g
        self.pin_b = pin_b
        self.common_anode = common_anode
        self._state = self.STATE_OFF
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._init_gpio()

    def _init_gpio(self):
        if RPI_GPIO_AVAILABLE:
            try:
                GPIO.setmode(GPIO.BCM)
                GPIO.setwarnings(False)
                for pin in (self.pin_r, self.pin_g, self.pin_b):
                    GPIO.setup(pin, GPIO.OUT, initial=GPIO.HIGH if self.common_anode else GPIO.LOW)
            except Exception as e:
                print(f"[!] Warning initializing RPi.GPIO: {e}")
        else:
            print("[*] RPi.GPIO not detected. Running RGB LED in simulation/mock mode.")

    def _set_pins(self, r: int, g: int, b: int):
        if self.common_anode:
            r, g, b = (1 - r), (1 - g), (1 - b)
        if RPI_GPIO_AVAILABLE:
            try:
                GPIO.output(self.pin_r, GPIO.HIGH if r else GPIO.LOW)
                GPIO.output(self.pin_g, GPIO.HIGH if g else GPIO.LOW)
                GPIO.output(self.pin_b, GPIO.HIGH if b else GPIO.LOW)
            except Exception:
                pass

    def set_state(self, state: str):
        with self._lock:
            self._state = state

    def get_state(self) -> str:
        with self._lock:
            return self._state

    def start(self):
        if self._thread is None or not self._thread.is_alive():
            self._stop_event.clear()
            self._thread = threading.Thread(target=self._run, daemon=True, name="RGB-Status-Thread")
            self._thread.start()

    def _run(self):
        toggle = 0
        while not self._stop_event.is_set():
            with self._lock:
                st = self._state

            if st == self.STATE_OFF:
                self._set_pins(0, 0, 0)
                time.sleep(0.1)

            elif st == self.STATE_STARTUP_YELLOW:
                # Yellow blinking: Red + Green
                toggle = 1 if toggle == 0 else 0
                self._set_pins(toggle, toggle, 0)
                time.sleep(0.5)

            elif st == self.STATE_SURVEY_WHITE:
                # White blinking: Red + Green + Blue
                toggle = 1 if toggle == 0 else 0
                self._set_pins(toggle, toggle, toggle)
                time.sleep(0.5)

            elif st == self.STATE_GREEN_SOLID:
                # Solid Green
                self._set_pins(0, 1, 0)
                time.sleep(0.1)

            elif st == self.STATE_TRANSMIT_BLUE:
                # Blue blinking
                toggle = 1 if toggle == 0 else 0
                self._set_pins(0, 0, toggle)
                time.sleep(0.3)

            elif st == self.STATE_RED_SOLID:
                # Solid Red (Error)
                self._set_pins(1, 0, 0)
                time.sleep(0.1)

            else:
                self._set_pins(0, 0, 0)
                time.sleep(0.1)

    def trigger_error(self):
        """Immediately set solid Red LED to indicate error state."""
        self.set_state(self.STATE_RED_SOLID)
        self._set_pins(1, 0, 0)

    def cleanup(self):
        """Clean shutdown: turns off all LEDs and resets GPIO."""
        self._state = self.STATE_OFF
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.3)
        self._set_pins(0, 0, 0)
        if RPI_GPIO_AVAILABLE:
            try:
                GPIO.cleanup()
            except Exception:
                pass


# ==================== SERIAL PORT RESOLUTION ====================
def find_accessible_port(preferred_port, fallbacks, device_name="Device"):
    """
    Finds the first existing and accessible serial port from preferred and fallback list.
    """
    candidates = [preferred_port] + [p for p in fallbacks if p != preferred_port]
    for port in candidates:
        if os.path.exists(port) or (sys.platform.startswith("win") and port.upper().startswith("COM")):
            try:
                ser = Serial(port, 115200, timeout=0.2)
                ser.close()
                print(f"[+] Verified accessible {device_name} port: {port}")
                return port
            except (SerialException, OSError):
                pass
    return None


# ==================== SERIAL & AT HELPERS ====================
def send_at(ser, cmd, wait=0.5):
    """Send an AT command with a fixed wait (used for config, not data)."""
    ser.write((cmd.strip() + "\r\n").encode("ascii"))
    time.sleep(wait)
    return ser.read(ser.in_waiting or 128).decode("ascii", errors="replace").strip()


def wait_for_ok(ser, timeout=SEND_TIMEOUT):
    """
    Block until the LoRa module replies +OK (or +ERR), or timeout expires.
    The module sends +OK only AFTER the packet is fully transmitted over the air.
    """
    deadline = time.time() + timeout
    buf = ""
    while time.time() < deadline:
        if ser.in_waiting:
            buf += ser.read(ser.in_waiting).decode("ascii", errors="replace")
            if "+OK" in buf or "+ERR" in buf:
                break
        time.sleep(0.005)
    return buf.strip()


# ==================== HARDWARE AUTO-CONFIGURATION ====================
def auto_configure_base(gnss_port):
    """
    Sweeps common baud rates to find the receiver, forces it to 115200,
    disables NMEA/MSM7 to save bandwidth, and activates GPS + Galileo + BeiDou
    MSM4 messages only. GLONASS (1084) and GLONASS biases (1230) are disabled.
    """
    print(f"\n[*] Auto-configuring Base Station on {gnss_port}...")
    print("[*] Forcing 115200 baud, enabling GPS+Galileo+BeiDou MSM4, disabling GLONASS/NMEA/MSM7...")

    common_bauds = [115200, 38400, 57600, 9600, 230400, 460800]

    cfg_data = [
        # 0. GLONASS signal tracking: left enabled so base uses GLONASS for its own PVT.
        ("CFG_SIGNAL_GLO_ENA", 1),
        ("CFG_SIGNAL_GLO_L1_ENA", 1),
        ("CFG_SIGNAL_GLO_L2_ENA", 1),

        # 1. Force Baud to 115200 on UART1
        ("CFG_UART1_BAUDRATE", 115200),

        # 2. Protocol out: RTCM3 and UBX on, NMEA off (kills bandwidth bloat)
        ("CFG_UART1OUTPROT_RTCM3X", 1),
        ("CFG_UART1OUTPROT_UBX", 1),
        ("CFG_UART1OUTPROT_NMEA", 0),
        ("CFG_USBOUTPROT_RTCM3X", 1),
        ("CFG_USBOUTPROT_UBX", 1),
        ("CFG_USBOUTPROT_NMEA", 0),

        # 3. ENABLE GPS + Galileo + BeiDou MSM4 and base position (UART1 & USB)
        ("CFG_MSGOUT_RTCM_3X_TYPE1005_UART1", 1),  # Base Position
        ("CFG_MSGOUT_RTCM_3X_TYPE1074_UART1", 1),  # GPS MSM4
        ("CFG_MSGOUT_RTCM_3X_TYPE1084_UART1", 0),  # GLONASS MSM4 -- DISABLED
        ("CFG_MSGOUT_RTCM_3X_TYPE1094_UART1", 1),  # Galileo MSM4
        ("CFG_MSGOUT_RTCM_3X_TYPE1124_UART1", 1),  # BeiDou MSM4
        ("CFG_MSGOUT_RTCM_3X_TYPE1230_UART1", 0),  # GLONASS Code-Phase Biases -- DISABLED

        ("CFG_MSGOUT_RTCM_3X_TYPE1005_USB", 1),
        ("CFG_MSGOUT_RTCM_3X_TYPE1074_USB", 1),    # GPS MSM4
        ("CFG_MSGOUT_RTCM_3X_TYPE1084_USB", 0),    # GLONASS MSM4 -- DISABLED
        ("CFG_MSGOUT_RTCM_3X_TYPE1094_USB", 1),    # Galileo MSM4
        ("CFG_MSGOUT_RTCM_3X_TYPE1124_USB", 1),    # BeiDou MSM4
        ("CFG_MSGOUT_RTCM_3X_TYPE1230_USB", 0),    # GLONASS Code-Phase Biases -- DISABLED

        # 4. DISABLE MSM7 (UART1 & USB) to prevent large packet bursts
        ("CFG_MSGOUT_RTCM_3X_TYPE1077_UART1", 0),
        ("CFG_MSGOUT_RTCM_3X_TYPE1087_UART1", 0),
        ("CFG_MSGOUT_RTCM_3X_TYPE1097_UART1", 0),
        ("CFG_MSGOUT_RTCM_3X_TYPE1127_UART1", 0),

        ("CFG_MSGOUT_RTCM_3X_TYPE1077_USB", 0),
        ("CFG_MSGOUT_RTCM_3X_TYPE1087_USB", 0),
        ("CFG_MSGOUT_RTCM_3X_TYPE1097_USB", 0),
        ("CFG_MSGOUT_RTCM_3X_TYPE1127_USB", 0),
    ]

    configured = False
    for baud in common_bauds:
        try:
            ser = Serial(gnss_port, baud, timeout=0.2)
            msg = UBXMessage.config_set(layers=1, transaction=0, cfgData=cfg_data)
            ser.write(msg.serialize())
            ser.flush()
            time.sleep(0.1)
            ser.close()
            configured = True
        except (SerialException, OSError):
            pass

    if configured:
        print("[+] Base configuration complete. Module locked to 115200 baud.")
        return True
    else:
        print(f"[-] Failed to configure Base on {gnss_port}.")
        return False


def auto_configure_lora(port):
    """
    Auto-detect and fully configure the TX LoRa module.
    ADDRESS=100, NETWORKID=5, BAND=915000000, PARAMETER=9,9,1,12, BAUD=115200
    """
    print(f"\n[*] Auto-configuring TX LoRa module on {port}...")
    common_bauds = [115200, 57600, 38400, 9600, 230400, 460800]

    for baud in common_bauds:
        try:
            ser = Serial(port, baud, timeout=0.5)
            ser.reset_input_buffer()
            ser.write(b"AT\r\n")
            time.sleep(0.3)
            reply = ser.read(ser.in_waiting or 128).decode("ascii", errors="ignore")

            if "+OK" in reply:
                print(f"[+] Found LoRa module at {baud} baud.")
                if baud != 115200:
                    print("    -> Setting baud to 115200...")
                    ser.write(b"AT+IPR=115200\r\n")
                    time.sleep(0.3)
                    ser.close()
                    ser = Serial(port, 115200, timeout=0.5)
                    time.sleep(0.2)

                params = [
                    ("ADDRESS",   f"AT+ADDRESS={LORA_ADDR}"),
                    ("NETWORKID", f"AT+NETWORKID={NETWORK_ID}"),
                    ("BAND",      f"AT+BAND={BAND_HZ}"),
                    ("PARAMETER", f"AT+PARAMETER={LORA_PARAM}"),
                    ("BAUD",      "AT+IPR=115200"),
                ]
                for label, cmd in params:
                    ser.reset_input_buffer()
                    ser.write((cmd + "\r\n").encode("ascii"))
                    time.sleep(0.3)
                    resp = ser.read(ser.in_waiting or 128).decode("ascii", errors="ignore")
                    status = f"Success! (Response: {resp.strip()!r})" if "+OK" in resp else f"FAIL ({resp.strip()!r})"
                    print(f"    {label}: {status}")

                ser.close()
                print("[+] TX LoRa configuration complete.\n")
                return True
            ser.close()
        except (SerialException, OSError):
            pass

    print("[-] Could not find LoRa module or auto-config failed.")
    return False


# ==================== SURVEY FUNCTIONS ====================
def send_cfg(port, baud, cfg):
    ser = Serial(port, baud, timeout=2)
    msg = UBXMessage.config_set(layers=1, transaction=0, cfgData=cfg)
    ser.write(msg.serialize())
    ser.close()


def start_survey(gnss_port, gnss_baud, duration):
    acc_raw = int(round(50000 / 0.1))   # 5m in 0.1mm units -- effectively ignored
    cfg = [
        ("CFG_TMODE_MODE",         1),
        ("CFG_TMODE_SVIN_MIN_DUR", duration),
        ("CFG_TMODE_SVIN_ACC_LIMIT", acc_raw),
    ]
    send_cfg(gnss_port, gnss_baud, cfg)
    print(f"[+] Survey-In command sent -- Target duration: {duration}s.")


def set_gnss_output_rate(gnss_port, gnss_baud, rate_hz):
    """
    Sets GNSS measurement/nav rate via UBX CFG_RATE_MEAS (period in ms)
    and CFG_RATE_NAV (nav solutions per measurement, left at 1).
    """
    period_ms = int(round(1000 / rate_hz))
    cfg = [
        ("CFG_RATE_MEAS", period_ms),
        ("CFG_RATE_NAV", 1),
    ]
    send_cfg(gnss_port, gnss_baud, cfg)
    print(f"[+] GNSS output rate set to {rate_hz}Hz (period {period_ms}ms).")


def poll_svin(ser):
    ser.reset_input_buffer()
    ser.write(UBXMessage("NAV", "NAV-SVIN", POLL).serialize())
    ubr = UBXReader(ser)
    for _ in range(200):
        _, parsed = ubr.read()
        if parsed and parsed.identity == "NAV-SVIN":
            return parsed
    return None


def check_survey(gnss_port, gnss_baud, poll_interval=SURVEY_POLL_INTERVAL_S):
    """
    Polls NAV-SVIN every `poll_interval` seconds and prints live status.
    Returns True when survey converges (valid=1).
    """
    print(f"\n[*] Polling survey status every {poll_interval}s until valid=1...\n")
    ser = Serial(gnss_port, gnss_baud, timeout=2)
    try:
        while True:
            p = poll_svin(ser)
            if p is None:
                print("  [survey] Waiting for NAV-SVIN response...")
            else:
                raw_acc = getattr(p, "meanAcc", None)
                acc_mm = round(raw_acc / 10, 1) if isinstance(raw_acc, (int, float)) else "?"
                valid = getattr(p, "valid", "?")
                active = getattr(p, "active", "?")
                dur = getattr(p, "dur", "?")
                print(f"  [survey] Active={active} | Valid={valid} | Elapsed={dur}s | Mean Accuracy={acc_mm}mm")
                if str(valid) in ("1", "True"):
                    print(f"\n[+] Survey converged successfully (valid=1 in {dur}s, acc={acc_mm}mm)!\n")
                    return True
            time.sleep(poll_interval)
    except KeyboardInterrupt:
        print("\n[!] Survey check interrupted by user.")
        return False
    finally:
        ser.close()


# ==================== LORA TRANSMIT (v2.2 SF9) ====================
def lora_send_message(lora_ser, msg_type: int, raw_bytes: bytes, epoch_seq: int) -> bool:
    """
    Send one RTCM3 message over LoRa with TX-stamped seq_id (v2.2 SF9).
    - Single payload if len <= 231 hex chars.
    - Equal-split 2-way fragmentation if len > 231 hex chars.
    - Single fragment transmission: [frag1, frag2] (DUPLICATE_FRAGMENTS = False)
      to fit comfortably within the 0.5Hz (2.0s) epoch airtime window.
    - Retry logic: 1 additional attempt if AT+SEND misses +OK.
    """
    hex_str = raw_bytes.hex()
    hex_len = len(hex_str)
    seq_tag = f"{epoch_seq % 32:02d}"   # 2-digit decimal sequence (00-31)

    if hex_len <= MAX_HEX_CHARS:
        sends = [(f"{msg_type}:", seq_tag + hex_str)]
    else:
        half = (hex_len + 1) // 2
        assert half <= MAX_HEX_CHARS, (
            f"msg {msg_type} too large for 2-way split ({hex_len} hex chars, "
            f"half={half} exceeds MAX_HEX_CHARS={MAX_HEX_CHARS})"
        )
        frag1 = (f"{msg_type}_1:", seq_tag + hex_str[:half])
        frag2 = (f"{msg_type}_2:", seq_tag + hex_str[half:])

        if DUPLICATE_FRAGMENTS:
            sends = [frag1, frag1, frag2, frag2]
        else:
            sends = [frag1, frag2]

    lora_ser.reset_input_buffer()
    all_ok = True

    for i, (header, data) in enumerate(sends):
        payload = header + data
        cmd = f"AT+SEND=0,{len(payload)},{payload}\r\n"
        t0 = time.time()
        lora_ser.write(cmd.encode("ascii"))
        reply = wait_for_ok(lora_ser)
        elapsed = time.time() - t0
        ok = "+OK" in reply

        if not ok:
            print(f"  TX {header[:-1]:8s} | seq={seq_tag} | {len(payload):3d} chars | "
                  f"{elapsed:.2f}s | FAIL({reply!r}) [attempt 1/2]")
            # TX retry logic (1 additional attempt)
            time.sleep(INTER_CHUNK_GAP_S)
            t0_retry = time.time()
            lora_ser.write(cmd.encode("ascii"))
            reply_retry = wait_for_ok(lora_ser)
            elapsed_retry = time.time() - t0_retry
            ok = "+OK" in reply_retry
            status = "OK(retry 1/1)" if ok else f"FAIL({reply_retry!r})(retry 1/1)"
            print(f"  TX {header[:-1]:8s} | seq={seq_tag} | {len(payload):3d} chars | "
                  f"{elapsed_retry:.2f}s | {status}")
        else:
            status = "OK" if ok else f"FAIL({reply!r})"
            print(f"  TX {header[:-1]:8s} | seq={seq_tag} | {len(payload):3d} chars | "
                  f"{elapsed:.2f}s | {status}")

        all_ok = all_ok and ok
        if i < len(sends) - 1 and sends[i][0] == sends[i + 1][0]:
            time.sleep(INTER_DUPLICATE_GAP_S)
        else:
            time.sleep(INTER_CHUNK_GAP_S)

    return all_ok


# ==================== GNSS READER THREAD ====================
def gnss_reader_worker(gnss_ser, out_queue, stop_event):
    """
    Continuously reads RTCM3 messages off the GNSS serial port
    and pushes valid KEEP_TYPES messages onto out_queue.
    """
    rtr = RTCMReader(gnss_ser, quitonerror=0)
    for raw, parsed in rtr:
        if stop_event.is_set():
            break
        if parsed is None or raw is None:
            continue
        try:
            mt = int(parsed.identity)
        except (TypeError, ValueError):
            continue
        if mt not in KEEP_TYPES:
            continue

        try:
            out_queue.put_nowait((mt, raw))
        except queue.Full:
            try:
                out_queue.get_nowait()  # Drop oldest
            except queue.Empty:
                pass
            try:
                out_queue.put_nowait((mt, raw))
            except queue.Full:
                pass


# ==================== STREAM LOOP WITH INCOMPLETE EPOCH GUARD ====================
def stream_loop(gnss_port, gnss_baud, lora_port, lora_baud, lora_address, rgb=None):
    """
    Streams RTCM3 1005+1074+1094+1124 corrections from GNSS receiver to LoRa broadcast.
    Tracks incomplete epoch flushes. If counter > 5, halts and turns ON solid Red LED.
    """
    print(f"\nSetting GNSS output rate to {GNSS_RATE_HZ}Hz...")
    set_gnss_output_rate(gnss_port, gnss_baud, GNSS_RATE_HZ)
    time.sleep(0.5)

    gnss_ser = Serial(gnss_port, gnss_baud, timeout=2)
    # Flush OS buffer so RTCMReader doesn't read stale cut-off message
    gnss_ser.reset_input_buffer()
    time.sleep(0.1)

    lora_ser = Serial(lora_port, lora_baud, timeout=1)
    time.sleep(0.2)
    lora_ser.reset_input_buffer()

    print(f"\n{'=' * 75}")
    print(f"[+] STREAMING ACTIVE: 1005+1074+1094+1124 (GPS+Galileo+BeiDou MSM4)")
    print(f"    GNSS Source : {gnss_port} @ {gnss_baud} baud")
    print(f"    LoRa Radio  : {lora_port} @ {lora_baud} baud (Address {lora_address}, 915MHz, SF9)")
    print(f"    Incomplete Limit: > {INCOMPLETE_EPOCH_LIMIT} flushes triggers Error State")
    print(f"{'=' * 75}\n")

    msg_queue = queue.Queue(maxsize=QUEUE_MAXSIZE)
    stop_event = threading.Event()
    reader_thread = threading.Thread(
        target=gnss_reader_worker,
        args=(gnss_ser, msg_queue, stop_event),
        daemon=True,
    )
    reader_thread.start()

    epoch_buf = {}
    epoch_num = 0
    incomplete_epoch_counter = 0

    try:
        while True:
            try:
                mt, raw = msg_queue.get(timeout=1.0)
            except queue.Empty:
                continue

            if mt in epoch_buf:
                incomplete_epoch_counter += 1
                print(f"\n[Epoch {epoch_num} incomplete, flushing | Incomplete Counter: {incomplete_epoch_counter}/{INCOMPLETE_EPOCH_LIMIT}]\n")
                epoch_buf = {}

                # Guard check: if incomplete counter exceeds threshold (> 5)
                if incomplete_epoch_counter > INCOMPLETE_EPOCH_LIMIT:
                    print(f"\n[FATAL ERROR] Incomplete epoch counter exceeded limit ({incomplete_epoch_counter} > {INCOMPLETE_EPOCH_LIMIT})!")
                    print("[!] Stopping LoRa transmission and setting Constant Red Error LED.")
                    if rgb:
                        rgb.trigger_error()
                    break

            epoch_buf[mt] = raw

            print(f"\nEpoch {epoch_num + 1} | msg {mt} | {len(raw)}B raw "
                  f"| seq={epoch_num % 32:02d} | queue depth {msg_queue.qsize()}")

            send_success = lora_send_message(lora_ser, mt, raw, epoch_seq=epoch_num)
            if not send_success:
                print(f"  [WARNING] Epoch {epoch_num} / msg {mt} had a send failure after retry!")

            time.sleep(INTER_MESSAGE_GAP_S)

            if EPOCH_COMPLETE.issubset(epoch_buf):
                epoch_num += 1
                incomplete_epoch_counter = 0  # Reset incomplete counter on clean complete epoch
                print(f"--- Epoch {epoch_num} complete (next seq={epoch_num % 32:02d}) ---\n")
                epoch_buf = {}

    except KeyboardInterrupt:
        print("\n[!] Stream stopped cleanly by user.")
    finally:
        stop_event.set()
        gnss_ser.close()
        lora_ser.close()


# ==================== HEADLESS SERVICE ENTRYPOINT ====================
def main():
    print("=" * 75)
    print("  Raspberry Pi Headless RTK Base Station Service (RPIE_RTK_TK_V2.2_SF9V2.py)")
    print(f"  Status LED Pinout: Red=GPIO{PIN_RED}, Green=GPIO{PIN_GREEN}, Blue=GPIO{PIN_BLUE}")
    print(f"  Survey Duration  : {SURVEY_DURATION_S}s")
    print(f"  GNSS Rate        : {GNSS_RATE_HZ}Hz")
    print(f"  LoRa Parameter   : {LORA_PARAM} (SF9/BW500k/CR1/P12)")
    print("=" * 75)

    rgb = RGBStatusLed(pin_r=PIN_RED, pin_g=PIN_GREEN, pin_b=PIN_BLUE, common_anode=LED_COMMON_ANODE)
    rgb.start()

    try:
        # 1. Startup Indication: Yellow blinking light for 5 seconds
        print("\n[*] Service started. Indication: Blinking Yellow LED for 5 seconds...")
        rgb.set_state(RGBStatusLed.STATE_STARTUP_YELLOW)
        time.sleep(5.0)

        # 2. Check and Resolve COM Ports
        print("\n[*] Checking GNSS and LoRa serial ports...")
        gnss_port = find_accessible_port(DEFAULT_GNSS_PORT, GNSS_PORT_FALLBACKS, device_name="GNSS Base")
        lora_port = find_accessible_port(DEFAULT_LORA_PORT, LORA_PORT_FALLBACKS, device_name="LoRa Module")

        if not gnss_port or not lora_port:
            print("\n[FATAL ERROR] Missing COM port(s) or unable to access serial ports:")
            print(f"    GNSS Port: {gnss_port or 'NOT FOUND / INACCESSIBLE'}")
            print(f"    LoRa Port: {lora_port or 'NOT FOUND / INACCESSIBLE'}")
            print("[!] Switching LED to Constant Red and halting.")
            rgb.trigger_error()
            while True:
                time.sleep(1.0)

        # 3. Hardware Auto-Configuration
        print(f"\n[*] Configuring GNSS Base ({gnss_port}) and LoRa Module ({lora_port})...")
        base_ok = auto_configure_base(gnss_port)
        lora_ok = auto_configure_lora(lora_port)

        if not base_ok or not lora_ok:
            print("\n[FATAL ERROR] Hardware auto-configuration failed!")
            print(f"    GNSS Base Config : {'OK' if base_ok else 'FAILED'}")
            print(f"    LoRa Module Config: {'OK' if lora_ok else 'FAILED'}")
            print("[!] Switching LED to Constant Red and halting.")
            rgb.trigger_error()
            while True:
                time.sleep(1.0)

        # 4. Survey-In (60s with White Blinking Light)
        print(f"\n[*] Starting {SURVEY_DURATION_S}s Base Survey-In. Indication: Blinking White LED...")
        rgb.set_state(RGBStatusLed.STATE_SURVEY_WHITE)
        start_survey(gnss_port, GNSS_BAUD, SURVEY_DURATION_S)

        # 5. Monitor Survey status live until valid=1
        converged = check_survey(gnss_port, GNSS_BAUD, poll_interval=SURVEY_POLL_INTERVAL_S)
        if not converged:
            print("[!] Survey check stopped without convergence. Exiting.")
            rgb.cleanup()
            return

        # 6. Valid Survey Indication: Constant Solid Green Light for 5 seconds
        print("\n[+] Valid survey confirmed! Indication: Constant Solid Green LED for 5 seconds...")
        rgb.set_state(RGBStatusLed.STATE_GREEN_SOLID)
        time.sleep(5.0)

        # 7. Start LoRa RTCM Transmission: Blue Blinking Light
        print("\n[+] Starting LoRa RTCM3 Broadcast. Indication: Blinking Blue LED...")
        rgb.set_state(RGBStatusLed.STATE_TRANSMIT_BLUE)
        stream_loop(gnss_port, GNSS_BAUD, lora_port, LORA_BAUD, LORA_ADDR, rgb=rgb)

        # If stream_loop exited due to error (> 5 incomplete epochs), hold error state
        if rgb.get_state() == RGBStatusLed.STATE_RED_SOLID:
            print("[!] Service halted in Error State (Constant Red LED).")
            while True:
                time.sleep(1.0)

        rgb.cleanup()

    except KeyboardInterrupt:
        print("\n[!] Service stopped cleanly by user.")
        rgb.cleanup()
    except Exception as e:
        print(f"\n[FATAL ERROR] Service encountered unhandled exception: {e}")
        import traceback
        traceback.print_exc()
        rgb.trigger_error()
        while True:
            time.sleep(1.0)


if __name__ == "__main__":
    main()
