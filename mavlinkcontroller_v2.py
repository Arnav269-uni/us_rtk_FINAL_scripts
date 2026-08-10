import math
import threading
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

import config


class MavlinkController:
    """
    Single owner of the MAVLink connection to the FC (e.g. udpin:127.0.0.1:14550).

    Anything that needs to talk to the FC on this companion computer —
    velocity/yaw-rate setpoints, telemetry, RTCM injection — goes through
    this one instance instead of each caller opening its own
    mavutil.mavlink_connection() to the same port. Two listeners on the
    same udpin port is unreliable (only one can actually own the socket),
    and even a single reused UDP socket needs writes serialized across
    threads or you risk interleaved bytes on the wire.

    Sends SET_POSITION_TARGET_LOCAL_NED velocity + yaw_rate setpoints
    directly to the flight controller in GUIDED mode, using the
    mavlink2.MAVLink-direct pattern with srcComponent=196.

    Also runs a single background telemetry thread that reads both:
      - GLOBAL_POSITION_INT -> lat/lon/heading, for geofence checks
      - HEARTBEAT           -> current flight mode string, so the
                                avoidance FSM's mode supervisor can
                                tell AUTO from GUIDED from a human
                                override (LOITER/RTL/STABILIZE/etc.)

    And exposes send_rtcm() for forwarding RTCM3 correction frames
    (received over LoRa) to this FC via GPS_RTCM_DATA, ported from the
    standalone LORA_RTK_RX diagnostic script so the LoRa RX thread can
    share this connection instead of opening its own.
    """

    # bit flags for POSITION_TARGET_TYPEMASK
    IGNORE_PX = 1
    IGNORE_PY = 2
    IGNORE_PZ = 4
    IGNORE_VX = 8
    IGNORE_VY = 16
    IGNORE_VZ = 32
    IGNORE_AX = 64
    IGNORE_AY = 128
    IGNORE_AZ = 256
    IGNORE_FORCE = 512
    IGNORE_YAW = 1024
    IGNORE_YAW_RATE = 2048

    # velocity + yaw_rate only: ignore position, accel, force, yaw
    VELOCITY_YAWRATE_MASK = (
        IGNORE_PX | IGNORE_PY | IGNORE_PZ
        | IGNORE_AX | IGNORE_AY | IGNORE_AZ
        | IGNORE_FORCE
        | IGNORE_YAW
    )

    # How stale telemetry (position or mode) can be before the getters
    # refuse to hand it out (seconds).
    TELEMETRY_MAX_AGE_S = 2.0

    # ---- RTCM fragmentation (ported from LORA_RTK_RX_id_200_v2_logs.py) ----
    RTCM_MAX_FRAG_LEN = 180
    RTCM_MAX_FRAGMENTS = 4

    def __init__(
        self,
        connection_string=None,
        baud=None,
        src_component=None,
    ):
        connection_string = connection_string or config.MAVLINK_CONNECTION
        baud = baud or config.MAVLINK_BAUD
        src_component = src_component or config.MAVLINK_SRC_COMPONENT

        print(f"Connecting to MAVLink on {connection_string} @ {baud}...")

        self.conn = mavutil.mavlink_connection(
            connection_string,
            baud=baud,
        )

        print("Waiting for heartbeat...")
        self.conn.wait_heartbeat(timeout=10.0)

        self.target_system = self.conn.target_system
        self.target_component = self.conn.target_component

        if self.target_system == 0:
            raise RuntimeError("[mavlink] FATAL: No heartbeat received from FC within 10 seconds.")

        print(
            f"Heartbeat received "
            f"(sysid={self.target_system}, compid={self.target_component})"
        )

        # Raw mavlink2.MAVLink instance, matching your confirmed-working
        # hardware pattern (rather than going through conn.mav).
        self.mav = mavlink2.MAVLink(
            self.conn,
            srcSystem=self.conn.source_system,
            srcComponent=src_component,
        )

        self._seq = 0

        # Every outgoing write (velocity setpoints, RTCM injection) goes
        # through this lock so two threads can't interleave bytes on the
        # same underlying socket.
        self._write_lock = threading.Lock()

        # ---- Telemetry (position/heading + flight mode) ----
        self._telemetry_lock = threading.Lock()
        self._lat = None
        self._lon = None
        self._heading_rad = None
        self._position_time = 0.0

        self._mode = None
        self._mode_time = 0.0

        self._telemetry_running = False
        self._telemetry_thread = None

    # ====================================
    # Mode / arming
    # ====================================

    def set_guided_mode(self):

        mode_id = self.conn.mode_mapping()["GUIDED"]

        self.conn.mav.set_mode_send(
            self.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )

        print("Requested GUIDED mode.")

    def set_auto_mode(self):

        mode_id = self.conn.mode_mapping()["AUTO"]

        self.conn.mav.set_mode_send(
            self.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )

        print("Requested AUTO mode.")

    def arm(self):

        print("Arming...")

        self.conn.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, 0, 0, 0, 0, 0, 0,
        )

        self.conn.motors_armed_wait()

        print("Armed.")

    def prearm_stream(self, seconds=1.0, rate_hz=10.0):
        """
        ArduPilot wants to already be receiving SET_POSITION_TARGET_LOCAL_NED
        setpoints before/while switching into GUIDED for velocity control.
        Call this right before set_guided_mode().
        """

        n = int(seconds * rate_hz)

        for _ in range(max(n, 1)):
            self.send_velocity(0.0, 0.0, 0.0, 0.0)
            time.sleep(1.0 / rate_hz)

    # ====================================
    # Telemetry (position + heading + flight mode)
    # ====================================

    def start_telemetry(self):
        """
        Start the background GLOBAL_POSITION_INT / HEARTBEAT listener.

        NOTE: pymavlink's recv_match() on a shared connection isn't
        safe to call concurrently from multiple threads. arm() and
        motors_armed_wait() also read from this connection, so call
        this *after* your arm/mode setup sequence finishes (that's
        where DroneAvoidance calls it) rather than during __init__.

        Only this thread ever calls recv_match()/reads from the socket —
        the RTCM path only writes, so there's no read-side contention to
        worry about when you add send_rtcm() calls from another thread.
        """

        if self._telemetry_running:
            return

        self._telemetry_running = True
        self._telemetry_thread = threading.Thread(
            target=self._telemetry_loop,
            daemon=True,
        )
        self._telemetry_thread.start()

        print("Telemetry thread started (GLOBAL_POSITION_INT + HEARTBEAT).")

    def _telemetry_loop(self):

        while self._telemetry_running:

            msg = self.conn.recv_match(
                type=["GLOBAL_POSITION_INT", "HEARTBEAT"],
                blocking=True,
                timeout=1.0,
            )

            if msg is None:
                continue

            msg_type = msg.get_type()

            if msg_type == "GLOBAL_POSITION_INT":
                with self._telemetry_lock:
                    self._lat = msg.lat / 1e7
                    self._lon = msg.lon / 1e7

                    # hdg is centidegrees, 0..35999, 65535 = unknown.
                    if msg.hdg != 65535:
                        self._heading_rad = math.radians(msg.hdg / 100.0)

                    self._position_time = time.time()

            elif msg_type == "HEARTBEAT":
                # Ignore heartbeats from GCS/other components on the
                # link — only trust the autopilot's own.
                if msg.get_srcComponent() != mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
                    continue

                try:
                    mode = mavutil.mode_string_v10(msg)
                except Exception:
                    mode = None

                if mode is not None:
                    with self._telemetry_lock:
                        self._mode = mode
                        self._mode_time = time.time()

    def get_position(self):
        """
        Returns (lat, lon, heading_rad) or None if we don't have fresh
        telemetry yet (thread not started, no GPS fix, or stale data).
        """

        with self._telemetry_lock:
            if self._lat is None or self._lon is None or self._heading_rad is None:
                return None

            if time.time() - self._position_time > self.TELEMETRY_MAX_AGE_S:
                return None

            return self._lat, self._lon, self._heading_rad

    def get_mode(self):
        """
        Returns the current flight mode string (e.g. "AUTO", "GUIDED",
        "LOITER", "RTL") or None if unknown/stale.
        """

        with self._telemetry_lock:
            if self._mode is None:
                return None

            if time.time() - self._mode_time > self.TELEMETRY_MAX_AGE_S:
                return None

            return self._mode

    # ====================================
    # Velocity command
    # ====================================

    def send_velocity(self, vx, vy, vz, yaw_rate):
        """
        vx: forward (m/s, body frame)
        vy: right   (m/s, body frame)
        vz: down    (m/s, body frame, positive = descend)
        yaw_rate: rad/s, positive = clockwise (yaw RIGHT),
                  negative = counter-clockwise (yaw LEFT).
                  Verified on hardware 2026-08-01.
        """

        time_boot_ms = int(time.time() * 1000) & 0xFFFFFFFF

        msg = self.mav.set_position_target_local_ned_encode(
            time_boot_ms,
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            self.VELOCITY_YAWRATE_MASK,
            0, 0, 0,          # x, y, z (ignored)
            vx, vy, vz,       # vx, vy, vz
            0, 0, 0,          # afx, afy, afz (ignored)
            0.0,              # yaw (ignored)
            yaw_rate,
        )

        with self._write_lock:
            self.conn.write(msg.pack(self.mav))

    # ====================================
    # RTCM forwarding (ported from LORA_RTK_RX_id_200_v2_logs.py)
    # ====================================

    def send_rtcm(self, frame: bytes, seq_id: int):
        """
        Forward a raw RTCM3 frame to this FC via GPS_RTCM_DATA, sharing
        this controller's single connection instead of opening a second
        mavlink_connection to the same udpin port.

        frame:  raw RTCM3 bytes reassembled from the LoRa link.
        seq_id: the TX-stamped sequence id (0-31) for this epoch, so all
                4 FCs in the swarm apply the same seq to the same
                correction — pass through whatever RtcmReassembler.feed()
                returned, don't generate a local counter here.

        Returns a list of (flags_or_seq, length) tuples describing what
        was sent (mirrors the old script's return value for logging), or
        None if the frame was too large to fit in RTCM_MAX_FRAGMENTS
        chunks of RTCM_MAX_FRAG_LEN bytes.
        """
        max_frag = self.RTCM_MAX_FRAG_LEN

        if len(frame) > max_frag * self.RTCM_MAX_FRAGMENTS:
            return None

        seq_bits = (seq_id & 0x1F) << 3
        sent = []

        if len(frame) <= max_frag:
            chunk = frame + b"\x00" * (max_frag - len(frame))
            with self._write_lock:
                self.mav.gps_rtcm_data_send(seq_bits, len(frame), chunk)
            sent.append((seq_bits, len(frame)))
            return sent

        offset = 0
        fragment_id = 0
        while offset < len(frame) and fragment_id < self.RTCM_MAX_FRAGMENTS:
            piece = frame[offset: offset + max_frag]
            flags = 1 | ((fragment_id & 0x03) << 1) | seq_bits
            chunk = piece + b"\x00" * (max_frag - len(piece))
            with self._write_lock:
                self.mav.gps_rtcm_data_send(flags, len(piece), chunk)
            sent.append((flags, len(piece)))
            offset += max_frag
            fragment_id += 1
            if offset < len(frame):
                time.sleep(0.005)  # 5ms settling gap outside lock to keep velocity thread unblocked

        if len(frame) % max_frag == 0 and fragment_id < self.RTCM_MAX_FRAGMENTS:
            time.sleep(0.005)
            flags = 1 | ((fragment_id & 0x03) << 1) | seq_bits
            with self._write_lock:
                self.mav.gps_rtcm_data_send(flags, 0, b"\x00" * max_frag)
            sent.append((flags, 0))

        return sent

    def close(self):

        self._telemetry_running = False

        if self._telemetry_thread is not None:
            self._telemetry_thread.join(timeout=2.0)

        try:
            self.conn.close()
        except Exception:
            pass
