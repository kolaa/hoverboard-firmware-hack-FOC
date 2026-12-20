#!/usr/bin/env python3
"""Bench test of the ARM/DISARM protocol over the hoverboard feedback UART.

Sends neutral MotorCommand frames continuously (like the ROS driver) and
exercises DISARM / ARM / neutral confirmation / command loss, decoding the
ARM status frames.

No motor motion is requested: every command is neutral or sent while disarmed.

Usage: python test/bench_arm_test.py [COM9]
"""
import random
import struct
import sys
import time

import serial

# --- protocol ---------------------------------------------------------------
START_CMD     = 0xABCD
START_ARM     = 0xABC0
START_STATUS  = 0xABC1
START_DIAG    = 0xABCF
ARM_VERSION   = 1
CMD_DISARM    = 0
CMD_ARM       = 1
STATE_NAMES   = {0: "DISARMED", 1: "WAIT_NEUTRAL", 2: "ARMED"}
REASON_NAMES  = {0: "none", 1: "not neutral", 2: "motor fault", 3: "stale",
                 4: "bad command", 5: "button", 6: "emergency", 7: "no input"}
LEN_FEEDBACK  = 26
LEN_DIAG      = 40
LEN_STATUS    = 14


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cmd_frame(steer, speed):
    start = START_CMD
    chk = start ^ (steer & 0xFFFF) ^ (speed & 0xFFFF)
    return struct.pack('<HhhH', start, steer, speed, chk)


def arm_frame(session, seq, command):
    body = struct.pack('<HBBHH', START_ARM, ARM_VERSION, command, session, seq)
    return body + struct.pack('<H', crc16(body))


def xor_words(data, words):
    chk = 0
    for i in range(words):
        chk ^= data[2 * i] | (data[2 * i + 1] << 8)
    return chk


class Reader:
    """Parses the mixed frame stream and remembers ARM statuses."""

    def __init__(self, ser):
        self.ser = ser
        self.buf = bytearray()
        self.statuses = []
        self.diag = []
        self.feedback = 0
        self.diag_count = 0
        self.last_fb = None

    def poll(self):
        n = self.ser.in_waiting
        if n:
            self.buf += self.ser.read(n)
        while len(self.buf) >= 2:
            start = self.buf[0] | (self.buf[1] << 8)
            length = {START_CMD: LEN_FEEDBACK, START_DIAG: LEN_DIAG,
                      START_STATUS: LEN_STATUS}.get(start)
            if length is None:
                del self.buf[0]
                continue
            if len(self.buf) < length:
                return
            frame = bytes(self.buf[:length])
            del self.buf[:length]
            if start == START_CMD:
                if crc16(frame[:LEN_FEEDBACK - 2]) == (frame[24] | (frame[25] << 8)):
                    self.feedback += 1
                    f = struct.unpack('<HhhhhhhhhhhHH', frame)
                    self.last_fb = {
                        "cmd1": f[1], "cmd2": f[2],
                        "speedR": f[3], "speedL": f[4],
                        "wheelR": f[5], "wheelL": f[6],
                        "left_dc": f[7], "right_dc": f[8],
                        "bat": f[9], "temp": f[10],
                    }
            elif start == START_DIAG:
                if crc16(frame[:LEN_DIAG - 2]) == (frame[38] | (frame[39] << 8)):
                    self.diag_count += 1
                    self.diag.append(frame)
            else:
                if crc16(frame[:12]) == (frame[12] | (frame[13] << 8)):
                    st = {
                        "state": frame[3], "command": frame[4], "result": frame[5],
                        "reason": frame[6],
                        "session": frame[8] | (frame[9] << 8),
                        "sequence": frame[10] | (frame[11] << 8),
                        "t": time.time(),
                    }
                    self.statuses.append(st)

    def last_status(self):
        return self.statuses[-1] if self.statuses else None

    def saw_state(self, state, since=0):
        return any(s["state"] == state for s in self.statuses[since:])


def pump(reader, ser, seconds, steer=0, speed=0, send=True):
    end = time.time() + seconds
    while time.time() < end:
        if send:
            ser.write(cmd_frame(steer, speed))
        reader.poll()
        time.sleep(0.005)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM9"

    if "--diag" in sys.argv:
        # Diagnostics only: no ARM commands, no state changes.
        ser = serial.Serial(port, 115200, timeout=0)
        reader = Reader(ser)
        end = time.time() + 2.0
        while time.time() < end:
            reader.poll()
            time.sleep(0.01)
        ser.close()
        if not reader.diag:
            print("no valid diagnostics frame received")
            return 1
        f = reader.diag[-1]
        u32 = lambda o: struct.unpack_from('<I', f, o)[0]
        u16 = lambda o: struct.unpack_from('<H', f, o)[0]
        print(f"diagnostics frames: {reader.diag_count}, feedback frames: {reader.feedback}")
        print(f"  version={f[2]} type={f[3]}")
        print(f"  reset_reason=0x{u16(4):04X} control_state={f[6]} status_flags=0x{f[7]:02X}")
        print(f"  command_age_ms={u16(8)} dma_restarts={u16(10)}")
        print(f"  foc_max_us={u16(12)} loop_max_us={u16(14)}")
        print(f"  uptime_ms={u32(16)} fault_flags=0x{u32(20):08X}")
        print(f"  uart_errors={u32(24)} checksum_errors={u32(28)}")
        print(f"  firmware_version=0x{u32(32):08X} diag_missed={u16(36)}")
        return 0

    ser = serial.Serial(port, 115200, timeout=0)
    reader = Reader(ser)
    time.sleep(0.2)
    reader.poll()

    results = []

    def check(name, cond, detail=""):
        results.append((name, cond))
        print(f"[{'PASS' if cond else 'FAIL'}] {name} {detail}")

    session = int(time.time()) & 0xFFFF   # monotonic like the ROS driver (wall clock seconds)
    seq = 0

    # Keep a valid command stream running (the firmware requires fresh input).
    pump(reader, ser, 0.3)

    # 1. DISARM establishes the session
    seq += 1
    ser.write(arm_frame(session, seq, CMD_DISARM))
    pump(reader, ser, 0.4)
    st = reader.last_status()
    check("DISARM acknowledged", st is not None and st["state"] == 0 and st["result"] == 0,
          f"state={STATE_NAMES.get(st['state']) if st else '-'}")

    # 2. ARM accepted, neutral already confirmed -> ARMED
    seq += 1
    ser.write(arm_frame(session, seq, CMD_ARM))
    pump(reader, ser, 0.6)
    st = reader.last_status()
    check("ARM acknowledged", st is not None and st["command"] == 1 and st["result"] == 0,
          f"result={st['result'] if st else '-'} reason={REASON_NAMES.get(st['reason']) if st else '-'}")
    check("Motors report ARMED", reader.saw_state(2))

    # 3. DISARM while armed
    n_before = len(reader.statuses)
    seq += 1
    ser.write(arm_frame(session, seq, CMD_DISARM))
    pump(reader, ser, 0.5)
    check("DISARM while armed -> DISARMED", reader.saw_state(0, n_before))
    pump(reader, ser, 0.3)
    check("No ARMED status after DISARM", not reader.saw_state(2, n_before))

    # 4. ARM rejected while the command is not neutral
    #    (send the non-neutral command first: the firmware evaluates the
    #    current command when the ARM frame is processed)
    pump(reader, ser, 0.3, speed=500)
    n_before = len(reader.statuses)
    seq += 1
    ser.write(arm_frame(session, seq, CMD_ARM))
    pump(reader, ser, 0.4, speed=500)
    st = reader.last_status()
    check("ARM rejected when not neutral",
          st is not None and st["result"] == 1 and st["reason"] == 1,
          f"reason={REASON_NAMES.get(st['reason']) if st else '-'}")
    pump(reader, ser, 0.3, speed=500)
    check("Not armed after rejected ARM", not reader.saw_state(2, n_before))
    seq += 1
    ser.write(arm_frame(session, seq, CMD_DISARM))
    pump(reader, ser, 0.3)

    # 5. ARM with neutral, then loss of the command stream -> revoke
    seq += 1
    ser.write(arm_frame(session, seq, CMD_ARM))
    pump(reader, ser, 0.5)
    check("ARM after neutral is accepted", reader.saw_state(2))
    n_before = len(reader.statuses)
    pump(reader, ser, 0.9, send=False)      # no commands: control timeout
    check("Command loss revokes ARM", reader.saw_state(0, n_before))
    pump(reader, ser, 0.5)                  # commands back, but no new ARM
    check("No automatic re-ARM", not reader.saw_state(2, n_before))

    # 6. Duplicate / stale ARM request is rejected
    seq_old = seq
    seq += 1
    ser.write(arm_frame(session, seq, CMD_ARM))
    pump(reader, ser, 0.3)
    ser.write(arm_frame(session, seq_old, CMD_ARM))   # older sequence
    pump(reader, ser, 0.3)
    st = reader.last_status()
    check("Stale ARM rejected", st is not None and st["reason"] == 3,
          f"reason={REASON_NAMES.get(st['reason']) if st else '-'}")

    # Leave the board disarmed.
    seq += 1
    ser.write(arm_frame(session, seq, CMD_DISARM))
    pump(reader, ser, 0.3)

    print(f"\nFrames: feedback={reader.feedback} diagnostics={reader.diag_count} arm_status={len(reader.statuses)}")
    ser.close()
    failed = sum(1 for _, ok in results if not ok)
    print(f"{len(results) - failed}/{len(results)} checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
