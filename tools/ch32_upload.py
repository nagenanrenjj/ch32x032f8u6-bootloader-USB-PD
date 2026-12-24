#!/usr/bin/env python3
"""Upload firmware to the CH32X032 serial bootloader."""

import argparse
import struct
import sys
import time
import zlib

try:
    import serial
except ImportError:
    sys.exit("pyserial is required: pip install pyserial")

SOF = b"\xAA\x55"
RESP_FLAG = 0x80

CMD_PING = 0x01
CMD_ERASE = 0x02
CMD_WRITE = 0x03
CMD_FINISH = 0x04
CMD_GO = 0x05
CMD_RESET = 0x06

STATUS_OK = 0x00
STATUS_NAMES = {
    0x01: "unknown command",
    0x02: "invalid argument",
    0x03: "flash operation failed",
    0x04: "sequence error",
    0x05: "CRC error",
    0x06: "no valid app",
    0x07: "invalid state",
}

MAGIC = b"CH32_BOOT"
PAGE_SIZE = 256
MAX_PAYLOAD = 260


class ProtocolError(Exception):
    pass


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(cmd, payload=b""):
    body = bytes([cmd]) + struct.pack("<H", len(payload)) + payload
    return SOF + body + struct.pack("<H", crc16(body))


class FrameReader:
    def __init__(self, ser):
        self.ser = ser
        self.buf = bytearray()

    def _pop_frame(self):
        while True:
            idx = self.buf.find(SOF)
            if idx < 0:
                if self.buf.endswith(b"\xAA"):
                    self.buf = self.buf[-1:]
                else:
                    self.buf.clear()
                return None
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < 5:
                return None
            length = self.buf[3] | (self.buf[4] << 8)
            if length > MAX_PAYLOAD:
                del self.buf[:2]
                continue
            total = 5 + length + 2
            if len(self.buf) < total:
                return None
            body = bytes(self.buf[2:5 + length])
            crc_rx = struct.unpack_from("<H", self.buf, 5 + length)[0]
            if crc16(body) != crc_rx:
                del self.buf[:2]
                continue
            cmd = self.buf[2]
            payload = bytes(self.buf[5:5 + length])
            del self.buf[:total]
            return cmd, payload

    def read(self, timeout):
        deadline = time.time() + timeout
        while True:
            frame = self._pop_frame()
            if frame is not None:
                return frame
            remaining = deadline - time.time()
            if remaining <= 0:
                return None
            self.ser.timeout = min(remaining, 0.05)
            chunk = self.ser.read(256)
            if chunk:
                self.buf.extend(chunk)


class Link:
    def __init__(self, ser):
        self.ser = ser
        self.reader = FrameReader(ser)

    def request(self, cmd, payload=b"", timeout=2.0, retries=3):
        last_err = "timeout"
        for _ in range(retries):
            self.ser.write(build_frame(cmd, payload))
            self.ser.flush()
            deadline = time.time() + timeout
            while True:
                remaining = deadline - time.time()
                if remaining <= 0:
                    break
                frame = self.reader.read(remaining)
                if frame is None:
                    break
                rcmd, rpayload = frame
                if rcmd != (cmd | RESP_FLAG):
                    continue
                if not rpayload:
                    raise ProtocolError("empty response")
                status = rpayload[0]
                extra = rpayload[1:]
                if status != STATUS_OK:
                    last_err = STATUS_NAMES.get(status, "status 0x%02X" % status)
                    if cmd == CMD_WRITE and status == 0x04 and len(extra) >= 4:
                        return status, extra
                    raise ProtocolError("%s failed: %s" % (cmd_name(cmd), last_err))
                return status, extra
        raise ProtocolError("%s failed: %s" % (cmd_name(cmd), last_err))


def cmd_name(cmd):
    return {
        CMD_PING: "PING",
        CMD_ERASE: "ERASE",
        CMD_WRITE: "WRITE",
        CMD_FINISH: "FINISH",
        CMD_GO: "GO",
        CMD_RESET: "RESET",
    }.get(cmd, "CMD 0x%02X" % cmd)


def wait_for_bootloader(link, timeout):
    print("发送跳转指令并等待 bootloader 响应...")
    end = time.time() + timeout
    while time.time() < end:
        link.ser.write(MAGIC)
        link.ser.flush()
        try:
            _, extra = link.request(CMD_PING, timeout=0.25, retries=1)
        except ProtocolError:
            time.sleep(0.05)
            continue
        if len(extra) < 11:
            raise ProtocolError("PING response too short")
        proto, major, minor = extra[0], extra[1], extra[2]
        app_addr, app_max = struct.unpack_from("<II", extra, 3)
        return proto, major, minor, app_addr, app_max
    raise ProtocolError("未检测到 bootloader，请检查接线/波特率/供电")


def upload(link, firmware, app_addr, app_max, do_go=True):
    size = len(firmware)
    if size == 0:
        raise ProtocolError("固件文件为空")
    if size > app_max:
        raise ProtocolError(
            "固件大小 %d 字节超过 APP 分区上限 %d 字节" % (size, app_max)
        )

    print("擦除 APP 分区 (%d 字节)..." % size)
    link.request(CMD_ERASE, struct.pack("<I", size), timeout=5.0)

    total = (size + PAGE_SIZE - 1) // PAGE_SIZE
    next_report = 0
    for page in range(total):
        offset = page * PAGE_SIZE
        chunk = firmware[offset:offset + PAGE_SIZE]
        expected_next = offset + len(chunk)
        payload = struct.pack("<I", offset) + chunk

        status, extra = link.request(CMD_WRITE, payload, timeout=2.0)
        if len(extra) < 4:
            raise ProtocolError("WRITE response too short")
        next_offset = struct.unpack_from("<I", extra, 0)[0]
        if next_offset != expected_next or (status != STATUS_OK and status != 0x04):
            raise ProtocolError(
                "第 %d 页写入失败: status=%d next_offset=%d" %
                (page, status, next_offset)
            )

        done = page + 1
        if done == total or done >= next_report:
            pct = done * 100 // total
            print("  写入 %3d%% (%d/%d 字节)" % (pct, min(done * PAGE_SIZE, size), size))
            next_report = done + max(1, total // 10)

    crc = zlib.crc32(firmware) & 0xFFFFFFFF
    print("校验固件 CRC32=0x%08X ..." % crc)
    _, extra = link.request(CMD_FINISH, struct.pack("<II", size, crc), timeout=5.0)
    if len(extra) >= 4:
        calc = struct.unpack_from("<I", extra, 0)[0]
        if calc != crc:
            raise ProtocolError("CRC 不一致: 设备计算 0x%08X" % calc)

    if do_go:
        print("跳转到业务固件...")
        link.request(CMD_GO, timeout=2.0)


def main():
    parser = argparse.ArgumentParser(description="CH32X032 串口固件升级工具")
    parser.add_argument("port", help="串口设备，例如 /dev/ttyUSB0")
    parser.add_argument("firmware", help="业务固件 bin，例如 .pio/build/app/firmware.bin")
    parser.add_argument("-b", "--baud", type=int, default=115200)
    parser.add_argument("--enter-timeout", type=float, default=3.0,
                        help="等待 bootloader 响应的秒数 (默认 3)")
    parser.add_argument("--no-go", action="store_true", help="升级完成后不自动跳转")
    args = parser.parse_args()

    with open(args.firmware, "rb") as f:
        firmware = f.read()
    print("固件: %s (%d 字节)" % (args.firmware, len(firmware)))

    with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
        time.sleep(0.1)
        ser.reset_input_buffer()
        link = Link(ser)
        proto, major, minor, app_addr, app_max = wait_for_bootloader(
            link, args.enter_timeout
        )
        print("已进入 bootloader v%d.%d，协议 v%d，APP 起始 0x%08X，最大 %d 字节"
              % (major, minor, proto, app_addr, app_max))
        if app_addr != 0x00003000:
            print("警告: 设备报告的 APP 地址与脚本默认 0x00003000 不同")

        upload(link, firmware, app_addr, app_max, do_go=not args.no_go)

    print("升级完成。")


if __name__ == "__main__":
    try:
        main()
    except ProtocolError as exc:
        sys.exit("错误: %s" % exc)
    except serial.SerialException as exc:
        sys.exit("串口错误: %s" % exc)
    except KeyboardInterrupt:
        sys.exit(130)
