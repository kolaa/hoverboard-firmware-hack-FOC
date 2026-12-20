#!/usr/bin/env python3
"""Slow motor bench test (wheels MUST be lifted, supply current limited).

Streams neutral commands, arms the board, ramps the speed up slowly while
watching the DC link currents and the battery voltage, then ramps down and
disarms. It aborts immediately (zero command + DISARM) on over-current, supply
sag or a stalled wheel.

Usage: python test/bench_motor_test.py [COM9] [max_rpm]
"""
import sys
import time

import serial

from bench_arm_test import (Reader, arm_frame, cmd_frame, CMD_ARM, CMD_DISARM,
                            STATE_NAMES)

MAX_DC_CURRENT = 120      # 0.01 A -> 1.2 A abort threshold (2 A supply)
MAX_RPM_STEP   = 1        # rpm increase per loop
STALL_TIME     = 0.5      # s above 20 rpm target without movement -> abort


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM9"
    target = int(sys.argv[2]) if len(sys.argv) > 2 else 80

    ser = serial.Serial(port, 115200, timeout=0)
    reader = Reader(ser)
    time.sleep(0.2)
    reader.poll()

    session = int(time.time()) & 0xFFFF
    seq = 0

    def pump(seconds, steer=0, speed=0):
        end = time.time() + seconds
        while time.time() < end:
            ser.write(cmd_frame(steer, speed))
            reader.poll()
            time.sleep(0.005)

    def ramp_down():
        for rpm in range(rpm, -1, -MAX_RPM_STEP):
            ser.write(cmd_frame(0, rpm))
            reader.poll()
            time.sleep(0.01)

    def abort(reason):
        print(f"ABORT: {reason}")
        if reader.last_fb:
            print("  last feedback:", reader.last_fb)
        end = time.time() + 0.2
        while time.time() < end:
            ser.write(cmd_frame(0, 0))
            reader.poll()
            time.sleep(0.005)
        ser.write(arm_frame(session, seq + 1, CMD_DISARM))
        pump(0.3)
        ser.close()
        sys.exit(2)

    pump(0.3)
    seq += 1
    ser.write(arm_frame(session, seq, CMD_DISARM))
    pump(0.3)
    seq += 1
    ser.write(arm_frame(session, seq, CMD_ARM))
    pump(0.4)
    if not reader.saw_state(2):
        print("ARM was not accepted (state:", STATE_NAMES.get(reader.last_status()["state"]) if reader.last_status() else "-", ")")
        ser.close()
        return 1
    print("ARMED, ramping up...")

    bat0 = reader.last_fb["bat"] if reader.last_fb else 0
    max_i = 0
    max_spd = 0
    rpm = 0
    stall_since = None
    end = time.time() + 3.0
    while time.time() < end:
        rpm = min(target, rpm + MAX_RPM_STEP)
        ser.write(cmd_frame(0, rpm))
        reader.poll()
        fb = reader.last_fb
        if fb:
            cur = max(abs(fb["left_dc"]), abs(fb["right_dc"]))
            spd = max(abs(fb["speedL"]), abs(fb["speedR"]))
            max_i = max(max_i, cur)
            max_spd = max(max_spd, spd)
            if cur > MAX_DC_CURRENT:
                abort(f"over-current {cur/100.0:.2f} A")
            if bat0 and fb["bat"] < bat0 * 0.8:
                abort(f"supply sag ({fb['bat']} < 80% of {bat0})")
            if rpm > 20 and spd < 3:
                if stall_since is None:
                    stall_since = time.time()
                elif time.time() - stall_since > STALL_TIME:
                    abort(f"no rotation at {rpm} rpm target")
            else:
                stall_since = None
        time.sleep(0.02)

    # Hold the target for 1 s and report
    end = time.time() + 1.0
    while time.time() < end:
        ser.write(cmd_frame(0, target))
        reader.poll()
        fb = reader.last_fb
        if fb:
            cur = max(abs(fb["left_dc"]), abs(fb["right_dc"]))
            max_i = max(max_i, cur)
            max_spd = max(max_spd, max(abs(fb["speedL"]), abs(fb["speedR"])))
            if cur > MAX_DC_CURRENT:
                abort(f"over-current {cur/100.0:.2f} A")
        time.sleep(0.01)

    fb = reader.last_fb or {}
    print(f"target={target} rpm  max_speed={max_spd} rpm  max_current={max_i/100.0:.2f} A")
    print(f"last: speedL={fb.get('speedL')} speedR={fb.get('speedR')} "
          f"left_dc={fb.get('left_dc')} right_dc={fb.get('right_dc')} bat={fb.get('bat')}")

    ramp_down()
    seq += 1
    ser.write(arm_frame(session, seq, CMD_DISARM))
    pump(0.3)
    print("DISARMED, done")
    ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
