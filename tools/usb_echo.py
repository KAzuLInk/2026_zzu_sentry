"""上位机 USB 往返测试。收到有效的 0x1E 测试帧后立即写回一个 0x01 字节。"""

import argparse
import struct

import serial
from serial.tools import list_ports


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def echoes(buffer):
    """按 V1 帧边界解析，保留跨 USB 包的半帧，跳过正常遥测。"""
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
        if frame[3] == 0x1E and length == 4:
            yield frame


def run(port):
    buffer = bytearray()
    count = 0
    with serial.Serial(port, 115200, timeout=0.2, write_timeout=0.1) as usb:
        print(f"{port} 已打开，在 Ozone 写 g_usb_test.enable = 1 开始。Ctrl+C 退出。")
        while True:
            # 只等待首字节，避免按固定块读取所引入的超时等待。
            data = usb.read(usb.in_waiting or 1)
            if not data:
                continue
            buffer.extend(data)
            for frame in echoes(buffer):
                if usb.write(b"\x01") != 1:
                    raise serial.SerialException("写入 0x01 应答失败")
                count += 1
                if count == 1 or count % 100 == 0:
                    sequence = struct.unpack_from("<I", frame, 4)[0]
                    print(f"已应答 {count} 包，最近序号 {sequence}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="例如 COM7 或 /dev/ttyACM0，默认自动识别")
    port = parser.parse_args().port
    if not port:
        ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x0483, 0x5740)]
        if len(ports) != 1:
            parser.error(f"检测到 {len(ports)} 个匹配的 STM32 USB 端口，请检查连接或指定端口。")
        port = ports[0]

    try:
        run(port)
    except KeyboardInterrupt:
        print("已退出回显。")
    except serial.SerialException as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
