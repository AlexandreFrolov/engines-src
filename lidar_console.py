#!/usr/bin/env python3
"""
Консольный вывод данных YDLIDAR X2 / X2N по COM-порту.

Установка:   pip install pyserial
Запуск:      python lidar_console.py --port COM7

Режимы:
  (по умолчанию)  раз в --every оборотов: сводка + таблица по секторам
                  (минимальная дальность в каждом секторе и столбик)
  --points        дополнительно печатает все точки оборота (угол, дальность)
  --raw           печатает сырые пакеты: hex + разбор всех полей и измерений
  --limit N       выйти после N пакетов (--raw) или N напечатанных оборотов

Формат пакета X2/X4 (little-endian):
  AA 55 | CT | LSN | FSA(2) | LSA(2) | CS(2) | LSN * Si(2)
  угол  = (значение >> 1) / 64  градусов (FSA, LSA)
  дальность = Si / 4  мм (0 = нет измерения)
  CS = XOR 16-битных слов: 0x55AA, (LSN<<8 | CT), FSA, LSA, все Si

Мотор включается сигналом DTR, поэтому DTR поднимается до открытия порта.
"""
import argparse
import math
import queue
import threading
import time

import serial

HEADER = b"\xaa\x55"


def parse_packets(buf, stats, check=True):
    """
    Достаёт из bytearray buf все полные пакеты и удаляет их оттуда.
    Возвращает список словарей с полями пакета и рассчитанными углами/дальностями.
    Неполный хвост остаётся в buf до следующего чтения.
    """
    out = []
    while True:
        i = buf.find(HEADER)
        if i < 0:
            del buf[:-1]  # последний байт может быть началом заголовка
            break
        if i > 0:
            del buf[:i]
        if len(buf) < 10:
            break

        ct = buf[2]
        lsn = buf[3]
        if lsn == 0 or lsn > 100:  # заведомо мусор, ищем следующий заголовок
            del buf[:2]
            continue

        total = 10 + 2 * lsn
        if len(buf) < total:
            break

        fsa = buf[4] | (buf[5] << 8)
        lsa = buf[6] | (buf[7] << 8)
        cs = buf[8] | (buf[9] << 8)
        samples = [buf[10 + 2 * k] | (buf[11 + 2 * k] << 8) for k in range(lsn)]

        cs_ok = None
        if check:
            calc = 0x55AA ^ (ct | (lsn << 8)) ^ fsa ^ lsa
            for si in samples:
                calc ^= si
            cs_ok = calc == cs
            if not cs_ok:
                stats["bad"] += 1
                del buf[:2]
                continue

        stats["ok"] += 1
        raw = bytes(buf[:total])
        del buf[:total]

        a0 = (fsa >> 1) / 64.0
        a1 = (lsa >> 1) / 64.0
        step = ((a1 - a0) % 360.0) / (lsn - 1) if lsn > 1 else 0.0

        angles, dists = [], []
        for k, si in enumerate(samples):
            d = si / 4.0
            ang = a0 + step * k
            if d > 0:
                # поправка угла на расстояние (из протокола X4/X2)
                ang += math.degrees(math.atan(21.8 * (155.3 - d) / (155.3 * d)))
            angles.append(ang % 360.0)
            dists.append(d)

        out.append({
            "raw": raw, "ct": ct, "lsn": lsn, "fsa": fsa, "lsa": lsa, "cs": cs,
            "cs_ok": cs_ok, "a0": a0, "a1": a1,
            "samples": samples, "angles": angles, "dists": dists,
        })
    return out


class Reader(threading.Thread):
    """Читает порт в отдельном потоке, собирает обороты и (опционально) отдаёт пакеты."""

    def __init__(self, ser, check=True, want_packets=False):
        super().__init__(daemon=True)
        self.ser = ser
        self.check = check
        self.stop_event = threading.Event()
        self.rev_q = queue.Queue(maxsize=200)                       # (n, углы, дальности, hz)
        self.pkt_q = queue.Queue(maxsize=2000) if want_packets else None
        self.stats = {"ok": 0, "bad": 0}
        self.revs = 0
        self.hz = 0.0
        self.bytes_rx = 0
        self._last_t = None

    def run(self):
        buf = bytearray()
        cur_a, cur_d = [], []
        prev_a0 = None
        while not self.stop_event.is_set():
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException:
                break
            if not data:
                continue
            self.bytes_rx += len(data)
            buf.extend(data)
            for pkt in parse_packets(buf, self.stats, self.check):
                if self.pkt_q is not None:
                    try:
                        self.pkt_q.put_nowait(pkt)
                    except queue.Full:
                        pass
                a0 = pkt["a0"]
                # новый оборот: угол начала пакета резко уменьшился (переход через 360 -> 0)
                if prev_a0 is not None and a0 < prev_a0 - 90 and cur_a:
                    now = time.time()
                    if self._last_t:
                        self.hz = 1.0 / (now - self._last_t)
                    self._last_t = now
                    self.revs += 1
                    try:
                        self.rev_q.put_nowait((self.revs, cur_a, cur_d, self.hz))
                    except queue.Full:
                        pass
                    cur_a, cur_d = [], []
                prev_a0 = a0
                cur_a.extend(pkt["angles"])
                cur_d.extend(pkt["dists"])

    def stop(self):
        self.stop_event.set()


def print_packet(pkt, n):
    ct, lsn = pkt["ct"], pkt["lsn"]
    cs_txt = {True: "ok", False: "ОШИБКА", None: "не проверялась"}[pkt["cs_ok"]]
    print(f"\n=== пакет #{n} ({len(pkt['raw'])} байт) ===")
    print("hex:", pkt["raw"].hex(" ").upper())
    print(f"  заголовок  AA 55")
    print(f"  CT  = 0x{ct:02X}  ({'начало оборота' if ct & 1 else 'обычный пакет'})")
    print(f"  LSN = {lsn}  (число измерений)")
    print(f"  FSA = 0x{pkt['fsa']:04X} -> {pkt['a0']:.2f}°")
    print(f"  LSA = 0x{pkt['lsa']:04X} -> {pkt['a1']:.2f}°")
    print(f"  CS  = 0x{pkt['cs']:04X}  контрольная сумма: {cs_txt}")
    print("   k   Si(hex)     Si   дальность, мм   угол, °")
    for k, (si, a, d) in enumerate(zip(pkt["samples"], pkt["angles"], pkt["dists"])):
        d_txt = f"{d:10.2f}" if d > 0 else "         0 "
        print(f"  {k:2d}   0x{si:04X}  {si:6d}   {d_txt}      {a:7.2f}")


def print_rev(n, ang, dist, hz, stats, args):
    valid = [(a, d) for a, d in zip(ang, dist) if d > 0]
    zero = len(dist) - len(valid)
    if valid:
        dmin = min(d for _, d in valid)
        dmax = max(d for _, d in valid)
        rng = f"мин/макс: {dmin:.0f}/{dmax:.0f} мм"
    else:
        rng = "нет валидных точек"
    print(f"\n[оборот {n}] точек: {len(dist)}  с дальностью: {len(valid)}  "
          f"нулевых: {zero}  {rng}  {hz:.1f} об/с  ok/bad: {stats['ok']}/{stats['bad']}")

    if args.sectors > 0:
        s_cnt = args.sectors
        w = 360.0 / s_cnt
        best = [None] * s_cnt
        cnt = [0] * s_cnt
        for a, d in valid:
            k = int(a // w) % s_cnt
            cnt[k] += 1
            if best[k] is None or d < best[k]:
                best[k] = d
        rmax_mm = args.range * 1000.0
        print("  сектор            точек   мин. дальность")
        for k in range(s_cnt):
            lo, hi = k * w, (k + 1) * w
            if best[k] is None:
                print(f"  {lo:5.0f}°..{hi:4.0f}°   {cnt[k]:5d}   {'-':>10}")
            else:
                bar = "#" * int(min(best[k], rmax_mm) / rmax_mm * 40)
                print(f"  {lo:5.0f}°..{hi:4.0f}°   {cnt[k]:5d}   {best[k]:7.0f} мм  {bar}")

    if args.points:
        print("  угол, °   дальность, мм")
        for a, d in sorted(zip(ang, dist)):
            print(f"  {a:7.2f}   {d:8.2f}" if d > 0 else f"  {a:7.2f}          0")


def main():
    p = argparse.ArgumentParser(description="YDLIDAR X2/X2N console viewer")
    p.add_argument("--port", default="COM7", help="COM-порт (по умолчанию COM7)")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--range", type=float, default=8.0, help="дальность для столбиков, м")
    p.add_argument("--sectors", type=int, default=12,
                   help="число секторов в таблице (0 = не печатать таблицу)")
    p.add_argument("--every", type=int, default=7,
                   help="печатать каждый N-й оборот (около 1 в секунду при 7 об/с)")
    p.add_argument("--points", action="store_true", help="печатать все точки оборота")
    p.add_argument("--raw", action="store_true", help="печатать сырые пакеты с разбором")
    p.add_argument("--limit", type=int, default=0,
                   help="остановиться после N пакетов (--raw) или N напечатанных оборотов")
    p.add_argument("--no-check", action="store_true", help="не проверять контрольную сумму")
    args = p.parse_args()

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 1
    ser.dtr = True   # включает мотор лидара через адаптер
    ser.rts = False
    ser.open()
    ser.reset_input_buffer()

    reader = Reader(ser, check=not args.no_check, want_packets=args.raw)
    reader.start()

    limit = args.limit if args.limit > 0 else (3 if args.raw else 0)
    printed = 0
    t_start = time.time()
    warned = False
    print(f"Порт {args.port}, {args.baud} бод. Ctrl+C - выход.")
    try:
        while limit == 0 or printed < limit:
            if args.raw:
                try:
                    pkt = reader.pkt_q.get(timeout=0.2)
                except queue.Empty:
                    pkt = None
                if pkt is not None:
                    printed += 1
                    print_packet(pkt, printed)
            else:
                try:
                    n, ang, dist, hz = reader.rev_q.get(timeout=0.2)
                except queue.Empty:
                    n = None
                if n is not None and n % max(1, args.every) == 0:
                    print_rev(n, ang, dist, hz, reader.stats, args)
                    printed += 1

            if not warned and time.time() - t_start > 3 and reader.bytes_rx == 0:
                warned = True
                print("Нет данных 3 секунды: проверьте порт, питание, DTR (мотор) и скорость.")
    except KeyboardInterrupt:
        pass
    finally:
        reader.stop()
        reader.join(timeout=2)
        ser.close()
        print(f"\nПринято байт: {reader.bytes_rx}, пакетов ok/bad: "
              f"{reader.stats['ok']}/{reader.stats['bad']}, оборотов: {reader.revs}")


if __name__ == "__main__":
    main()