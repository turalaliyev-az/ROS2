#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2_DRIVER UART telemetri okuyucu / decoder
=============================================

ESP32'nin UART0'indan gelen binary telemetri paketlerini (0xAA 0x55 baslikli)
decode eder ve ekrana okunabilir sekilde basar. Ayni zamanda acilista gelen
ASCII boot loglarini (ornegin "imu: CHIP_ID=...") da metin olarak gosterir.

Paket formati (29 byte, little-endian):
    [0..1]   = 0xAA 0x55 baslik
    [2..7]   = ax, ay, az   (int16,  birim g      -> /1000)
    [8..13]  = gx, gy, gz   (int16,  birim deg/s  -> /10)
    [14..19] = roll,pitch,yaw (int16,birim deg     -> /100)
    [20..23] = enc_l         (int32)
    [24..27] = enc_r         (int32)
    [28]     = checksum (byte 2..27 XOR)

Kullanim:
    python3 read_serial.py [PORT] [BAUD]

Ornek:
    python3 read_serial.py /dev/ttyUSB0 115200
    python3 read_serial.py            # portu otomatik bulur

Bagimlilik:
    pip install pyserial
"""

import sys
import time
import struct

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("HATA: pyserial kurulu degil.")
    print("Kurulum:  pip install pyserial")
    sys.exit(1)

SYNC = (0xAA, 0x55)
PACKET_LEN = 29

# Ortalama ekrana basma araligi (saniye). 0 = her paket.
PRINT_INTERVAL = 0.1


def list_serial_ports():
    return list(list_ports.comports())


def auto_detect_port():
    ports = list_serial_ports()
    if not ports:
        return None
    for p in ports:
        if p.device.startswith("/dev/ttyUSB") or p.device.startswith("/dev/ttyACM"):
            return p.device
    return ports[0].device


def decode_packet(data):
    """29 byte'lik paketi dict'e cevirir. Gecersizse None."""
    if len(data) != PACKET_LEN:
        return None
    if data[0] != SYNC[0] or data[1] != SYNC[1]:
        return None

    ax, ay, az = struct.unpack_from("<hhh", data, 2)
    gx, gy, gz = struct.unpack_from("<hhh", data, 8)
    roll, pitch, yaw = struct.unpack_from("<hhh", data, 14)
    enc_l, enc_r = struct.unpack_from("<ii", data, 20)

    chk = 0
    for b in data[2:28]:
        chk ^= b
    crc_ok = (chk == data[28])

    d = {
        "ax_g": ax / 1000.0,
        "ay_g": ay / 1000.0,
        "az_g": az / 1000.0,
        "gx_dps": gx / 10.0,
        "gy_dps": gy / 10.0,
        "gz_dps": gz / 10.0,
        "roll_deg": roll / 100.0,
        "pitch_deg": pitch / 100.0,
        "yaw_deg": yaw / 100.0,
        "enc_l": enc_l,
        "enc_r": enc_r,
        "crc_ok": crc_ok,
    }

    imu_zero = (ax == 0 and ay == 0 and az == 0 and
                gx == 0 and gy == 0 and gz == 0 and
                roll == 0 and pitch == 0 and yaw == 0)
    d["imu_zero"] = imu_zero

    return d


def format_packet(d, n):
    crc = "OK " if d["crc_ok"] else "HATA"
    line = (
        f"[#{n:06d}] crc={crc} | "
        f"ax={d['ax_g']:+7.3f} ay={d['ay_g']:+7.3f} az={d['az_g']:+7.3f} g | "
        f"gx={d['gx_dps']:+7.2f} gy={d['gy_dps']:+7.2f} gz={d['gz_dps']:+7.2f} dps | "
        f"roll={d['roll_deg']:+7.2f} pitch={d['pitch_deg']:+7.2f} yaw={d['yaw_deg']:+7.2f} deg | "
        f"encL={d['enc_l']:8d} encR={d['enc_r']:8d}"
    )
    if d["imu_zero"]:
        line += "   <<< IMU TAMAMI SIFIR!"
    return line


class TextLineCollector:
    """Binary akisin arasina karisan ASCII boot loglarini yakalayip basar."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, b):
        if b == 0x0A:  # \n
            if self.buf:
                sys.stdout.write(self.buf.decode("utf-8", errors="replace").rstrip() + "\n")
                sys.stdout.flush()
                self.buf.clear()
        elif b == 0x0D:  # \r (yok say)
            pass
        elif 0x20 <= b <= 0x7E or b == 0x09:
            self.buf.append(b)
            if len(self.buf) > 200:
                sys.stdout.write(self.buf.decode("utf-8", errors="replace") + "\n")
                sys.stdout.flush()
                self.buf.clear()
        else:
            if self.buf:
                sys.stdout.write(self.buf.decode("utf-8", errors="replace") + "\n")
                sys.stdout.flush()
                self.buf.clear()


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else auto_detect_port()
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

    if port is None:
        print("Seri port bulunamadi. Lutfen elle belirtin:")
        print("  python3 read_serial.py /dev/ttyUSB0 115200")
        sys.exit(1)

    print(f"Port: {port} @ {baud} baud")
    print("Acilis loglari (ASCII) ve decode edilmis telemetri asagida olacak...")
    print("Cikmak icin Ctrl+C\n")
    print("=" * 100)

    try:
        ser = serial.Serial(port, baud, timeout=1)
    except Exception as e:
        print(f"Port acilamadi ({port}): {e}")
        print("Not: portu bulmak icin 'ls /dev/ttyUSB* /dev/ttyACM*' deneyin.")
        sys.exit(1)

    pending = bytearray()
    text = TextLineCollector()
    packet_count = 0
    bad_crc = 0
    zero_imu = 0
    last_print = 0.0

    while True:
        try:
            chunk = ser.read(256)
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Okuma hatasi: {e}")
            break

        if not chunk:
            continue

        for b in chunk:
            if len(pending) == 0:
                if b == SYNC[0]:
                    pending.append(b)
                else:
                    text.feed(b)
            elif len(pending) == 1:
                if b == SYNC[1]:
                    pending.append(b)
                else:
                    # Yanlis 0xAA (paket basi degildi)
                    text.feed(SYNC[0])
                    text.feed(b)
                    pending.clear()
            else:
                pending.append(b)
                if len(pending) == PACKET_LEN:
                    d = decode_packet(bytes(pending))
                    packet_count += 1
                    if d is not None:
                        if not d["crc_ok"]:
                            bad_crc += 1
                        if d["imu_zero"]:
                            zero_imu += 1
                        now = time.time()
                        if (not d["crc_ok"] or d["imu_zero"]) or (now - last_print >= PRINT_INTERVAL):
                            print(format_packet(d, packet_count))
                            last_print = now
                    pending.clear()

    print("\n" + "=" * 100)
    print(f"Toplam paket: {packet_count}, CRC hatasi: {bad_crc}, IMU-tamami-sifir: {zero_imu}")
    try:
        ser.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()

