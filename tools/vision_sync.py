"""MiniPC 对时参考：只响应 0x16，解析 0x17；不发送运动、发射或心跳指令。"""

import argparse
import struct
import time

from vision_feedback_check import crc16, frames


PROBE = struct.Struct("<IIQ")
SNAPSHOT = struct.Struct("<IBBHq4Q8fhihhih")


def now_us():
    return time.monotonic_ns() // 1000


def frame(msg, payload):
    data = struct.pack("<BHB", 0xA5, len(payload), msg) + payload
    return data + struct.pack("<H", crc16(data))


def reply(probe, t2):
    # 保留原始 session、seq、t1。t3 之后只做组帧和写串口。
    return frame(0x06, probe + struct.pack("<QQ", t2, now_us()))


def parse_snapshot(payload):
    session, mode, state, bound, offset, *values = SNAPSHOT.unpack(payload)
    times = values[:4]  # IMU、大 Yaw、小 Yaw、Pitch；0 表示无采样
    pc_times = [t + offset if t and state == 2 else None for t in times]
    return {
        "session": session, "mode": mode, "state": state,
        "bound_us": bound, "offset_us": offset,
        "mcu_us": times, "pc_us": pc_times,
        "imu": values[4:10], "small_yaw_deg": values[10], "pitch_deg": values[11],
        "big_yaw_motor": values[12:15], "pitch_motor": values[15:18],
    }


def run(usb):
    buffer = bytearray()
    last_log = 0
    last_state = None
    while True:
        # 等到首字节就取走当前可读数据，不等待固定包长或整帧超时。
        data = usb.read(usb.in_waiting or 1)
        t2 = now_us()
        if not data:
            continue
        buffer.extend(data)
        batch = list(frames(buffer))
        for msg, payload in batch:
            if msg == 0x16 and len(payload) == PROBE.size:
                usb.write(reply(payload, t2))
        for msg, payload in batch:
            if msg == 0x15 and len(payload) == 5:
                session, mode = struct.unpack("<IB", payload)
                print(f"开始对时：session={session} mode={mode}", flush=True)
            elif msg == 0x17 and len(payload) == SNAPSHOT.size:
                s = parse_snapshot(payload)
                if s["state"] != last_state or t2 - last_log >= 1_000_000:
                    last_log, last_state = t2, s["state"]
                    print(f"state={last_state} offset_us={s['offset_us']} bound_us={s['bound_us']} "
                          f"PC_us[IMU,big,small,pitch]={s['pc_us']}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="例如 /dev/ttyACM0 或 COM7")
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.error("请先安装 pyserial")
    try:
        with serial.Serial(args.port, 115200, timeout=0.05, write_timeout=0.1) as usb:
            run(usb)
    except serial.SerialException as error:
        parser.error(str(error))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
