"""
lora_rtcm_receiver.py

RX side of the LoRa RTCM link, refactored out of
LORA_RTK_RX_id_200_v2_logs.py so it no longer opens its own
mavutil.mavlink_connection(). Instead it takes an already-connected
MavlinkController and calls controller.send_rtcm(), so this can run in
its own thread alongside velocity control / telemetry on the SAME udp
connection to the FC.

Everything else (module auto-config, packet framing, part-1/part-2
reassembly, RSSI/SNR diagnostic logging) is unchanged from the
diagnostic build.
"""

import threading
import time
from datetime import datetime

import serial

# ==================== CONFIG ====================
STALE_PENDING_TIMEOUT_S = 4.0   # 2 full epochs at 0.5Hz

# ==================== LOGGING THRESHOLDS ====================
RSSI_WARN_THRESHOLD = -90       # dBm: below this prints WARNING
RSSI_CRITICAL_THRESHOLD = -105  # dBm: below this prints CRITICAL
SNR_WARN_THRESHOLD = -10        # dB:  below this prints WARNING


# ==================== LoRa (RYLR998) driver ====================
class RYLR998:
    def __init__(self, port, baud, address, network_id, band, parameter, timeout=1):
        self.address = address
        self.network_id = network_id
        self.band = band
        self.parameter = parameter
        self._auto_config_lora(port, baud)
        self.ser = serial.Serial(port, baud, timeout=timeout)
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def _auto_config_lora(self, port, target_baud):
        print(f"\n[*] Auto-configuring RX LoRa module on {port}...")
        common_bauds = [115200, 57600, 38400, 9600, 230400]
        for b in common_bauds:
            try:
                temp_ser = serial.Serial(port, b, timeout=0.5)
                temp_ser.reset_input_buffer()
                temp_ser.write(b"AT\r\n")
                time.sleep(0.3)
                reply = temp_ser.read(temp_ser.in_waiting or 128).decode("ascii", errors="ignore")
                if "+OK" in reply:
                    print(f"[+] Found LoRa module at {b} baud.")

                    if b != target_baud:
                        print(f"    -> Setting baud to {target_baud}...")
                        temp_ser.write(f"AT+IPR={target_baud}\r\n".encode("ascii"))
                        time.sleep(0.3)
                        temp_ser.close()
                        temp_ser = serial.Serial(port, target_baud, timeout=0.5)
                        time.sleep(0.2)

                    sf, bw, cr, preamble = self.parameter
                    params = [
                        ("ADDRESS", f"AT+ADDRESS={self.address}"),
                        ("NETWORKID", f"AT+NETWORKID={self.network_id}"),
                        ("BAND", f"AT+BAND={self.band}"),
                        ("PARAMETER", f"AT+PARAMETER={sf},{bw},{cr},{preamble}"),
                        ("BAUD", f"AT+IPR={target_baud}"),
                    ]
                    for label, cmd in params:
                        temp_ser.reset_input_buffer()
                        temp_ser.write((cmd + "\r\n").encode("ascii"))
                        time.sleep(0.3)
                        resp = temp_ser.read(temp_ser.in_waiting or 128).decode("ascii", errors="ignore")
                        status = f"Success! (Response: {resp.strip()!r})" if "+OK" in resp else f"FAIL ({resp.strip()!r})"
                        print(f"    {label}: {status}")

                    temp_ser.close()
                    print("[+] RX LoRa configuration complete.")
                    return
                temp_ser.close()
            except serial.SerialException:
                pass
        print("[-] Could not find LoRa module or auto-config failed.")

    def receive(self, timeout=1.0):
        deadline = time.time() + timeout
        prefix = b"+RCV="
        buf = b""

        while time.time() < deadline:
            b = self.ser.read(1)
            if not b:
                continue
            buf += b
            if len(buf) > len(prefix):
                buf = buf[-len(prefix):]
            if buf == prefix:
                deadline = time.time() + 0.5
                break
        else:
            return None
        if buf != prefix:
            return None

        addr_str = self._read_until_comma(deadline)
        length_str = self._read_until_comma(deadline)
        if addr_str is None or length_str is None:
            return None
        try:
            src = int(addr_str)
            length = int(length_str)
        except ValueError:
            return None

        data = self._read_exact(length, deadline)
        if data is None:
            return None

        self._read_exact(1, deadline)  # consume the comma
        rssi_str = self._read_until_comma(deadline)
        snr_str = self._read_until(b"\r\n", deadline)

        try:
            rssi = int(rssi_str) if rssi_str is not None else None
        except ValueError:
            rssi = None
        try:
            snr = int(snr_str) if snr_str is not None else None
        except ValueError:
            snr = None

        return src, data, rssi, snr

    def _read_exact(self, n, deadline):
        out = b""
        while len(out) < n and time.time() < deadline:
            chunk = self.ser.read(n - len(out))
            out += chunk
        return out if len(out) == n else None

    def _read_until_comma(self, deadline):
        out = b""
        while time.time() < deadline:
            b = self.ser.read(1)
            if not b:
                continue
            if b == b",":
                return out.decode(errors="ignore")
            out += b
        return None

    def _read_until(self, marker, deadline):
        out = b""
        while time.time() < deadline:
            b = self.ser.read(1)
            if not b:
                continue
            out += b
            if out.endswith(marker):
                return out[: -len(marker)].decode(errors="ignore")
        return out.decode(errors="ignore") if out else None

    def close(self):
        self.ser.close()


# ==================== TX wire-format decoder ====================
class RtcmReassembler:
    """
    Parses v2 wire format: "<TYPE>:<SEQ><hex>" / "<TYPE>_1:<SEQ><hex>" / "<TYPE>_2:<SEQ><hex>"
    <SEQ> is a 2-digit decimal (00-31) stamped by the TX for the current epoch.
    Returns (msg_type, raw_bytes, seq_id) so the caller can pass the TX-stamped
    seq_id directly to controller.send_rtcm(), keeping all 4 FCs in sync.
    """

    def __init__(self):
        self._pending = {}         # msg_type -> (hex_str, seq_id) awaiting part 2
        self._pending_time = {}    # msg_type -> time.time() when part 1 was stored
        self._last_completed = {}  # msg_type -> seq_id of most recently reassembled msg

    def _purge_stale(self):
        """Remove orphaned part-1 entries older than STALE_PENDING_TIMEOUT_S."""
        now = time.time()
        stale = [k for k, t in self._pending_time.items()
                 if now - t > STALE_PENDING_TIMEOUT_S]
        for k in stale:
            self._pending.pop(k, None)
            self._pending_time.pop(k, None)
            print(f"  [rx] INFO: purged stale part-1 for msg {k} "
                  f"(no part-2 received within {STALE_PENDING_TIMEOUT_S}s)")

    def feed(self, ascii_payload: str):
        """
        Returns (msg_type, raw_bytes, seq_id) for a complete message,
        or (None, None, None) if malformed or still waiting for part 2.
        """
        self._purge_stale()

        if ":" not in ascii_payload:
            print(f"  [rx] WARNING: malformed payload (no ':'): {ascii_payload!r}")
            return None, None, None

        header, raw_data = ascii_payload.split(":", 1)

        if len(raw_data) < 2:
            print(f"  [rx] WARNING: payload too short for SEQ prefix: {ascii_payload!r}")
            return None, None, None
        try:
            seq_id = int(raw_data[:2])
        except ValueError:
            print(f"  [rx] WARNING: non-numeric SEQ prefix in: {ascii_payload!r}")
            return None, None, None
        hexdata = raw_data[2:]

        if "_" in header:
            type_str, part_str = header.split("_", 1)
            try:
                msg_type = int(type_str)
                part_num = int(part_str)
            except ValueError:
                print(f"  [rx] WARNING: bad split header: {header!r}")
                return None, None, None

            if part_num == 1:
                if msg_type in self._pending and self._pending[msg_type][1] == seq_id:
                    print(f"  [rx] INFO: duplicate part 1 for msg {msg_type} seq={seq_id:02d} received (expected)")
                self._pending[msg_type] = (hexdata, seq_id)
                self._pending_time[msg_type] = time.time()
                return None, None, None
            elif part_num == 2:
                entry = self._pending.pop(msg_type, None)
                self._pending_time.pop(msg_type, None)
                if entry is None:
                    if msg_type in self._last_completed and self._last_completed[msg_type] == seq_id:
                        print(f"  [rx] INFO: duplicate part 2 for msg {msg_type} seq={seq_id:02d} received (expected)")
                    else:
                        print(f"  [rx] WARNING: got part 2 of {msg_type} with no part 1 - dropping")
                    return None, None, None
                first_hex, stored_seq = entry
                if stored_seq != seq_id:
                    print(f"  [rx] WARNING: seq mismatch on part 2 of {msg_type} (part1={stored_seq:02d}, part2={seq_id:02d}) - dropping")
                    return None, None, None
                full_hex = first_hex + hexdata
                try:
                    raw = bytes.fromhex(full_hex)
                except ValueError:
                    print(f"  [rx] WARNING: reassembled {msg_type} has invalid hex - dropping")
                    return None, None, None
                self._last_completed[msg_type] = stored_seq
                return msg_type, raw, stored_seq
            else:
                print(f"  [rx] WARNING: unexpected part number in {header!r}")
                return None, None, None

        try:
            msg_type = int(header)
            raw = bytes.fromhex(hexdata)
        except ValueError:
            print(f"  [rx] WARNING: bad single-part payload: {ascii_payload!r}")
            return None, None, None
        return msg_type, raw, seq_id


# ==================== Diagnostic logger ====================
def _log_packet(msg_type, raw_len, rssi, snr, fc_result_str):
    if rssi is None:
        rssi_flag = "N/A"
    elif rssi <= RSSI_CRITICAL_THRESHOLD:
        rssi_flag = "CRITICAL"
    elif rssi <= RSSI_WARN_THRESHOLD:
        rssi_flag = "WARN"
    else:
        rssi_flag = "OK"

    if snr is None:
        snr_flag = "N/A"
    elif snr < SNR_WARN_THRESHOLD:
        snr_flag = "WARN"
    else:
        snr_flag = "OK"

    ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
    rssi_str = f"{rssi} dBm" if rssi is not None else "N/A"
    snr_str = f"{snr} dB" if snr is not None else "N/A"
    print(f"  [{ts}] msg {msg_type:4d} | {raw_len:3d}B | "
          f"RSSI={rssi_str:>10s} [{rssi_flag:8s}] | "
          f"SNR={snr_str:>8s} [{snr_flag:4s}] | FC: {fc_result_str}")

    if rssi_flag == "CRITICAL":
        print(f"  *** CRITICAL: RSSI={rssi} dBm is below {RSSI_CRITICAL_THRESHOLD} dBm "
              f"-- signal near loss threshold! Check antenna / separation ***")
    elif rssi_flag == "WARN":
        print(f"  !!! WARNING:  RSSI={rssi} dBm is in degraded zone "
              f"({RSSI_WARN_THRESHOLD} to {RSSI_CRITICAL_THRESHOLD} dBm) "
              f"-- possible EMI or range issue")

    if snr_flag == "WARN":
        print(f"  !!! WARNING:  SNR={snr} dB is below {SNR_WARN_THRESHOLD} dB "
              f"-- high noise floor, likely EMI interference")


# ==================== Receiver (runs in its own thread) ====================
class LoraRtcmReceiver:
    """
    Owns the LoRa serial link only. Forwards decoded RTCM frames to the
    FC through the shared MavlinkController instead of its own mavlink
    connection. Call .run() in a background thread; call .stop() to exit
    the loop cleanly (KeyboardInterrupt no longer applies once this is a
    thread instead of the main script).
    """

    def __init__(
        self,
        controller,
        lora_port,
        lora_baud=115200,
        address=200,
        network_id=5,
        band=915000000,
        parameter=(9, 9, 1, 12),  # Defaulted to SF9 matching TX
        idle_reset_seconds=5.0,
    ):
        self.controller = controller
        self.lora_port = lora_port
        self.lora_baud = lora_baud
        self.address = address
        self.network_id = network_id
        self.band = band
        self.parameter = parameter
        self.idle_reset_seconds = idle_reset_seconds

        self._stop_event = threading.Event()

    def stop(self):
        self._stop_event.set()

    def _new_lora(self):
        return RYLR998(
            self.lora_port,
            self.lora_baud,
            self.address,
            self.network_id,
            self.band,
            self.parameter,
        )

    def run(self):
        print(f"Hardcoded module ADDRESS: {self.address}  [DIAGNOSTIC LOGGING BUILD]")
        print(f"Hardcoded LoRa port: {self.lora_port}")
        print(f"RSSI thresholds  -- WARN: <={RSSI_WARN_THRESHOLD} dBm | "
              f"CRITICAL: <={RSSI_CRITICAL_THRESHOLD} dBm")
        print(f"SNR threshold    -- WARN: < {SNR_WARN_THRESHOLD} dB\n")

        lora = self._new_lora()
        reassembler = RtcmReassembler()
        last_rx_time = None

        print("\nListening for RTCM3 packets over LoRa (shared MAVLink connection).")
        print(f"Dynamic reset armed: {self.idle_reset_seconds}s of silence -> hard reset.\n")

        try:
            while not self._stop_event.is_set():
                packet = lora.receive(timeout=1.0)

                if packet is None:
                    if last_rx_time is not None and (time.time() - last_rx_time > self.idle_reset_seconds):
                        print(f"\n[!] WARNING: No data received for {self.idle_reset_seconds} seconds.")
                        print("[!] Triggering Hardware Reset on LoRa Module...")

                        lora.close()
                        time.sleep(0.5)
                        lora = self._new_lora()
                        reassembler = RtcmReassembler()
                        last_rx_time = None
                        print("[+] Reset Complete. Resuming listening...\n")
                    continue

                last_rx_time = time.time()
                src, data, rssi, snr = packet

                try:
                    ascii_payload = data.decode("ascii")
                except UnicodeDecodeError:
                    print(f"From {src} | non-ASCII payload ({len(data)} bytes) - skipping | "
                          f"RSSI={rssi} SNR={snr}")
                    continue

                print(f"\nFrom addr={src} | payload: {ascii_payload!r}")

                msg_type, raw, tx_seq = reassembler.feed(ascii_payload)
                if msg_type is None:
                    continue

                # Shared connection: goes out through controller's write
                # lock, so it can't interleave with velocity setpoints.
                result = self.controller.send_rtcm(raw, tx_seq)

                if result is None:
                    fc_result_str = "DROPPED-too-large"
                elif len(result) == 1:
                    _, length = result[0]
                    fc_result_str = f"OK-1pkt-{length}B"
                else:
                    fc_result_str = f"OK-{len(result)}frags"

                _log_packet(msg_type, len(raw), rssi, snr, fc_result_str)

        finally:
            lora.close()
            print("LoraRtcmReceiver stopped.")
