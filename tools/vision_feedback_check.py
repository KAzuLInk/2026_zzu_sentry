"""只读检查 STM32 USB 常规反馈 0x10～0x14 的长度、帧率和反馈值。"""

import argparse
import math
import struct
import time


FRAME_FORMATS = {
    0x10: "<" + "hih" * 4,
    0x11: "<hihhih",
    0x12: "<14f",
    0x13: "<HHB",
    0x14: "<BHB",
}
EXPECTED_LENGTHS = {key: struct.calcsize(fmt) for key, fmt in FRAME_FORMATS.items()}


def crc16(data):
    """长帧和短帧均使用固件的 Modbus CRC。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def frames(buffer):
    """保留分包留下的半帧；先校验，再按消息 ID 解析遥测。"""
    while len(buffer) >= 6:
        if buffer[0] != 0xA5:
            del buffer[0]
            continue
        length = int.from_bytes(buffer[1:3], "little")
        if length > 128:
            del buffer[0]
            continue
        size = length + 6
        if len(buffer) < size:
            break
        frame = bytes(buffer[:size])
        if crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
            del buffer[0]
            continue
        del buffer[:size]
        msg_id = frame[3]
        yield msg_id, frame[4:-2]


def summarize(samples, elapsed):
    """以完整观测窗口计数。间隔在同一种消息内计算。"""
    samples = sorted(samples)
    out = f"有效帧 {len(samples)}，接收率 {len(samples) / elapsed:.2f} Hz"
    gaps = sorted((b - a) * 1000 for a, b in zip(samples, samples[1:]))
    if gaps:
        p95 = gaps[math.ceil(len(gaps) * 0.95) - 1]
        out += (
            f"，间隔 min/p95/max = {gaps[0]:.2f}/{p95:.2f}/{gaps[-1]:.2f} ms"
            f"，峰峰值 {gaps[-1] - gaps[0]:.2f} ms"
        )
    return out


def run(usb, seconds):
    buffer = bytearray()
    samples = {key: [] for key in FRAME_FORMATS}
    unexpected = dict.fromkeys(FRAME_FORMATS, 0)
    latest = {}
    start = time.monotonic()
    deadline = start + seconds
    while time.monotonic() < deadline:
        data = usb.read(usb.in_waiting or 1)
        stamp = time.monotonic()
        if not data or stamp > deadline:
            continue
        buffer.extend(data)
        for msg_id, payload in frames(buffer):
            if msg_id not in FRAME_FORMATS:
                continue
            if len(payload) != EXPECTED_LENGTHS[msg_id]:
                unexpected[msg_id] += 1
                continue
            samples[msg_id].append(stamp)
            latest[msg_id] = struct.unpack(FRAME_FORMATS[msg_id], payload)

    print(f"观测窗口 {seconds:g} s；间隔为主机收包间隔，同一次读取的帧共用到达时间。")
    for msg_id in FRAME_FORMATS:
        print(f"0x{msg_id:02X}: {summarize(samples[msg_id], seconds)}")
        if unexpected[msg_id]:
            print(f"       另有 {unexpected[msg_id]} 帧协议长度与本工程不同。")
    if 0x11 in latest:
        _, yaw_mrad, _, _, pitch_mrad, _ = latest[0x11]
        print(f"0x11 最后一帧：大 Yaw={yaw_mrad} mrad，Pitch={pitch_mrad} mrad")
    if 0x12 in latest:
        yaw, small_yaw, small_pitch = (latest[0x12][i] for i in (0, 6, 7))
        print(f"0x12 最后一帧：IMU yaw={yaw:.3f}°，small_yaw={small_yaw:.3f}°，small_pitch={small_pitch:.3f}°")
    if 0x13 in latest:
        voltage, current, capacity = latest[0x13]
        print(f"0x13 最后一帧：电压={voltage} mV，电流={current} mA，电量={capacity}%（电压和电量为占位）")
    if 0x14 in latest:
        progress, hp, error = latest[0x14]
        print(f"0x14 最后一帧：比赛阶段={progress}，血量={hp}，错误码={error}（未接裁判时阶段和血量为 0）")
    return 0 if all(samples.values()) and not any(unexpected.values()) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="例如 COM7 或 /dev/ttyACM0，省略时自动识别")
    parser.add_argument("--seconds", type=float, default=30.0, help="统计时长，默认 30 秒")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds 必须为有限正数")
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        parser.error("缺少 pyserial，请在 MiniPC 执行 python -m pip install pyserial")

    port = args.port
    if port is None:
        ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x0483, 0x5740)]
        if len(ports) != 1:
            parser.error(f"检测到 {len(ports)} 个 STM32 USB 端口，请检查 USB 连接或指定端口")
        port = ports[0]

    try:
        with serial.Serial(port, 115200, timeout=0.05) as usb:
            print(f"正在读取 {port}，统计 {args.seconds:g} 秒；不会发送任何数据。", flush=True)
            return run(usb, args.seconds)
    except serial.SerialException as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
