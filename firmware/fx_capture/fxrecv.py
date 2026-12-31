#!/usr/bin/env python3
"""fx_capture の受信と復号
  python3 fxrecv.py /dev/ttyACM0        # USB シリアルから受信 (要 pyserial)
  python3 fxrecv.py -f cap_000.bin      # 保存済みのファイルを復号
"""
import argparse, struct, zlib
from collections import Counter

# 4B5B の符号表 (添字 0 - 15 が元の 4 ビット)
CODES = ["11110", "01001", "10100", "10101", "01010", "01011", "01110", "01111",
         "10010", "10011", "10110", "10111", "11010", "11011", "11100", "11101"]

def to_samples(data):
    # 各バイトの bit0 が最も古いサンプル
    return [(b >> i) & 1 for b in data for i in range(8)]

def decode(data, rate):
    # 戻り値: 変化の間隔の一覧と、見つかったフレーム (並び順, 本体, FCS の正否)
    s = to_samples(data)
    spb = rate / 125e6
    edges = [i for i in range(1, len(s)) if s[i] != s[i - 1]]
    runs = [b - a for a, b in zip(edges, edges[1:])]
    # 変化の間隔をビット数に直す。変化 = 1、変化のないビット = 0 (NRZI)
    bits = "".join("0" * (max(1, round(r / spb)) - 1) + "1" for r in runs)
    frames = []
    # 符号のビット順は両方試す (実際の 100BASE-FX は msb-first)
    for order, step in (("lsb-first", -1), ("msb-first", 1)):
        table = {c[::step]: n for n, c in enumerate(CODES)}
        ssd = "11000"[::step] + "10001"[::step]
        pos = bits.find(ssd)
        while pos >= 0:
            p, nib = pos + 10, []
            while bits[p:p + 5] in table:
                nib.append(table[bits[p:p + 5]])
                p += 5
            raw = bytes(nib[i] | nib[i + 1] << 4 for i in range(0, len(nib) - 1, 2))
            sfd = raw.find(0xD5, 0, 8)
            if sfd >= 0 and len(raw) - sfd - 1 >= 18:
                f = raw[sfd + 1:]
                ok = zlib.crc32(f[:-4]) == int.from_bytes(f[-4:], "little")
                frames.append((order, f, ok))
            pos = bits.find(ssd, pos + 10)
    return runs, frames

def show(data, rate, flags):
    # 間隔の分布が 3 付近に集まっていれば、サンプリングは正常
    runs, frames = decode(data, rate)
    print(f"{'manual' if flags & 1 else 'trigger'}: {len(runs)} runs, "
          f"run length histogram {sorted(Counter(min(r, 20) for r in runs).items())}")
    if not frames:
        print("  no frame")
    for order, f, ok in frames:
        print(f"  {order} len={len(f)} FCS={'OK' if ok else 'NG'} "
              f"dst={f[0:6].hex(':')} src={f[6:12].hex(':')} type=0x{f[12:14].hex()}")
        print("  " + f.hex(" "))

def read_exact(ser, n):
    # n バイトそろうまで待つ
    buf = b""
    while len(buf) < n:
        buf += ser.read(n - len(buf))
    return buf

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("-b", "--baud", type=int, default=921600)
    ap.add_argument("-f", "--file")
    a = ap.parse_args()
    if a.file:
        d = open(a.file, "rb").read()
        rate, flags, n = struct.unpack_from("<III", d)
        return show(d[12:12 + n * 4], rate, flags)
    if not a.port:
        ap.error("port or -f is required")
    import serial
    ser = serial.Serial(a.port, a.baud, timeout=1)
    count, win = 0, b""
    print("waiting...")
    while True:
        win = (win + ser.read(1))[-4:]
        if win != b"FXC1":
            continue
        hdr = read_exact(ser, 12)
        rate, flags, n = struct.unpack("<III", hdr)
        if n > 8192:
            continue
        data = read_exact(ser, n * 4)
        if zlib.crc32(data) != int.from_bytes(read_exact(ser, 4), "little"):
            print("transfer CRC error")
            continue
        name = f"cap_{count:03d}.bin"
        open(name, "wb").write(hdr + data)
        print(f"--- {name}")
        show(data, rate, flags)
        count += 1

if __name__ == "__main__":
    main()
