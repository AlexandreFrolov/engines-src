#!/usr/bin/env python3
"""
Живая визуализация YDLIDAR X2 / X2N по COM-порту с выделением границ комнаты.

Установка:   pip install pyserial numpy matplotlib
Запуск:      python lidar_view.py --port COM7 --range 8 --accum 5
Выход:       закройте окно или нажмите Ctrl+C

Важно: мотор на адаптере включается сигналом DTR, поэтому скрипт
поднимает DTR (dtr = True) до открытия порта. При закрытии порта мотор остановится.

Формат пакета X2/X4 (little-endian):
  AA 55 | CT | LSN | FSA(2) | LSA(2) | CS(2) | LSN * Si(2)
  угол  = (значение >> 1) / 64  градусов (FSA, LSA)
  дальность = Si / 4  мм (0 = нет измерения)
  CS = XOR 16-битных слов: 0x55AA, (LSN<<8 | CT), FSA, LSA, все Si

Диагностика в заголовке графика:
  точек      - сколько точек нарисовано в последнем обороте
  нулевых    - сколько измерений лидар вернул как 0 (нет отражения)
  ближе N м  - сколько точек ближе --min-range (корпус, провода, засветка)
  дальше N м - сколько точек отсечено по радиусу графика (--range)
  оборотов/с - скорость вращения
  ok/bad     - принятые пакеты / пакеты с ошибкой контрольной суммы

Границы комнаты (красные линии):
  Комната считается прямоугольной. По накопленным точкам подбирается угол
  поворота прямоугольника (стены - самые длинные прямые участки), затем для
  каждой из четырёх сторон ищется самая дальняя плотная линия точек.
  Если для стороны недостаточно точек (например, стена не видна), она не рисуется.
  Если найдены обе пары противоположных стен, в заголовке выводятся размеры комнаты.
"""
import argparse
import math
import threading
import time
from collections import deque

import numpy as np
import serial
import matplotlib.pyplot as plt

HEADER = b"\xaa\x55"


def parse_packets(buf, stats, check=True):
    """
    Достаёт из bytearray buf все полные пакеты и удаляет их оттуда.
    Возвращает список (угол_начала_пакета, [углы], [дальности_мм]).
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

        if check:
            calc = 0x55AA ^ (ct | (lsn << 8)) ^ fsa ^ lsa
            for si in samples:
                calc ^= si
            if calc != cs:
                stats["bad"] += 1
                del buf[:2]
                continue

        stats["ok"] += 1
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
        out.append((a0, angles, dists))
    return out


class Reader(threading.Thread):
    """Читает порт в отдельном потоке и собирает полные обороты."""

    def __init__(self, ser, check=True):
        super().__init__(daemon=True)
        self.ser = ser
        self.check = check
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.latest = None  # (углы_град, дальности_мм) последнего оборота
        self.revs = 0
        self.hz = 0.0
        self.stats = {"ok": 0, "bad": 0}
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
            buf.extend(data)
            for a0, angs, dists in parse_packets(buf, self.stats, self.check):
                # новый оборот: угол начала пакета резко уменьшился (переход через 360 -> 0)
                if prev_a0 is not None and a0 < prev_a0 - 90 and cur_a:
                    now = time.time()
                    with self.lock:
                        self.latest = (np.array(cur_a), np.array(cur_d))
                        self.revs += 1
                        if self._last_t:
                            self.hz = 1.0 / (now - self._last_t)
                        self._last_t = now
                    cur_a, cur_d = [], []
                prev_a0 = a0
                cur_a.extend(angs)
                cur_d.extend(dists)

    def stop(self):
        self.stop_event.set()


# ---------------------------------------------------------------------------
# Подбор прямоугольника комнаты
# ---------------------------------------------------------------------------
# Система координат: x - вправо (восток), y - вперёд (север).
# Угол лидара phi отсчитывается от севера по часовой стрелке:
#   x = r * sin(phi),  y = r * cos(phi),  phi = atan2(x, y)

def best_angle(x, y, rmax, bin_m):
    """
    Угол поворота th (рад), при котором проекции точек на оси
    u = (cos th, sin th) и v = (-sin th, cos th) дают самые острые пики,
    то есть стены прямоугольника лежат вдоль этих осей.
    """
    nb = int(2 * rmax / bin_m) + 3

    def score(th):
        c, s = math.cos(th), math.sin(th)
        total = 0.0
        for p in (x * c + y * s, -x * s + y * c):
            idx = ((p + rmax) / bin_m).astype(int)
            idx = idx[(idx >= 0) & (idx < nb)]
            h = np.bincount(idx, minlength=nb).astype(float)
            total += float((h * h).sum())
        return total

    coarse = np.radians(np.arange(0, 90, 2.0))
    best = max(coarse, key=score)
    fine = best + np.radians(np.arange(-2.0, 2.01, 0.25))
    return max(fine, key=score)


def find_wall(d, bin_m, min_pts):
    """
    d - расстояния точек до лидара вдоль одной оси в одну сторону (> 0).
    Возвращает расстояние до самой дальней плотной линии точек или None.
    """
    if d.size < min_pts:
        return None
    n = int(d.max() / bin_m) + 3
    cnt = np.bincount((d / bin_m).astype(int), minlength=n).astype(float)
    sm = np.convolve(cnt, np.ones(3), "same")  # устойчивость к слегка наклонной стене
    thr = max(float(min_pts), 0.25 * sm.max())
    idx = np.nonzero(sm >= thr)[0]
    if idx.size == 0:
        return None
    k = int(idx[-1])
    sel = d[(d >= (k - 1) * bin_m) & (d < (k + 2) * bin_m)]
    return float(np.median(sel)) if sel.size else None


def seg_to_polar(p0, p1, c, s, n=80):
    """Отрезок в осях (u, v) -> точки (theta, r) для полярного графика."""
    t = np.linspace(0.0, 1.0, n)
    u = p0[0] + (p1[0] - p0[0]) * t
    v = p0[1] + (p1[1] - p0[1]) * t
    x = u * c - v * s
    y = u * s + v * c
    return np.arctan2(x, y), np.hypot(x, y)


def fit_room(xy, rmax, bin_m=0.05, min_pts=10):
    """
    Подбирает прямоугольник по точкам xy (N x 2, метры).
    Возвращает (список_сторон, ширина, длина, поворот_град); ширина/длина = None,
    если не найдена пара противоположных стен. Или None, если точек мало.
    """
    if len(xy) < 30:
        return None
    x, y = xy[:, 0], xy[:, 1]
    th = best_angle(x, y, rmax, bin_m)
    c, s = math.cos(th), math.sin(th)
    pu = x * c + y * s
    pv = -x * s + y * c

    u_hi = find_wall(pu[pu > 0], bin_m, min_pts)
    u_lo = find_wall(-pu[pu < 0], bin_m, min_pts)
    v_hi = find_wall(pv[pv > 0], bin_m, min_pts)
    v_lo = find_wall(-pv[pv < 0], bin_m, min_pts)

    # Протяжённость стен: найденная стена с другой стороны или край облака точек
    lo_u, hi_u = np.percentile(pu, [1, 99])
    lo_v, hi_v = np.percentile(pv, [1, 99])
    u0 = -u_lo if u_lo is not None else lo_u
    u1 = u_hi if u_hi is not None else hi_u
    v0 = -v_lo if v_lo is not None else lo_v
    v1 = v_hi if v_hi is not None else hi_v

    sides = []
    if u_hi is not None:
        sides.append(seg_to_polar((u_hi, v0), (u_hi, v1), c, s))
    if u_lo is not None:
        sides.append(seg_to_polar((-u_lo, v0), (-u_lo, v1), c, s))
    if v_hi is not None:
        sides.append(seg_to_polar((u0, v_hi), (u1, v_hi), c, s))
    if v_lo is not None:
        sides.append(seg_to_polar((u0, -v_lo), (u1, -v_lo), c, s))

    size_u = (u_hi + u_lo) if (u_hi is not None and u_lo is not None) else None
    size_v = (v_hi + v_lo) if (v_hi is not None and v_lo is not None) else None
    # направление оси u как азимут от севера по часовой стрелке, по модулю 90
    bearing = (90.0 - math.degrees(th)) % 90.0
    return sides, size_u, size_v, bearing


def main():
    p = argparse.ArgumentParser(description="YDLIDAR X2/X2N viewer")
    p.add_argument("--port", default="COM7", help="COM-порт (по умолчанию COM7)")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--range", type=float, default=8.0, help="радиус графика, м")
    p.add_argument("--min-range", type=float, default=0.15,
                   help="минимальная дальность, м (всё ближе не рисуется, но считается)")
    p.add_argument("--accum", type=int, default=5,
                   help="сколько последних оборотов накладывать (1 = без накопления)")
    p.add_argument("--no-room", action="store_true", help="не рисовать границы комнаты")
    p.add_argument("--wall-bin", type=float, default=0.05,
                   help="ширина ячейки при поиске стен, м (по умолчанию 0.05)")
    p.add_argument("--wall-pts", type=int, default=10,
                   help="минимум точек на стену (при --accum 1 лучше 5-6)")
    p.add_argument("--no-check", action="store_true", help="не проверять контрольную сумму пакетов")
    args = p.parse_args()

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 1
    ser.dtr = True   # включает мотор лидара через адаптер
    ser.rts = False
    ser.open()
    ser.reset_input_buffer()

    reader = Reader(ser, check=not args.no_check)
    reader.start()

    fig = plt.figure(figsize=(8, 8))
    ax = fig.add_subplot(111, projection="polar")
    ax.set_theta_zero_location("N")  # 0 градусов - вперёд
    ax.set_theta_direction(-1)       # по часовой стрелке, как в протоколе
    ax.set_rlim(0, args.range)
    sc = ax.scatter([], [], s=8)
    wall_lines = [ax.plot([], [], color="red", linewidth=2, zorder=3)[0] for _ in range(4)]
    ax.set_title("Ожидание данных...")

    history = deque(maxlen=max(1, args.accum))
    last_rev = 0
    try:
        while plt.fignum_exists(fig.number):
            with reader.lock:
                latest, revs, hz = reader.latest, reader.revs, reader.hz
                ok, bad = reader.stats["ok"], reader.stats["bad"]
            if latest is not None and revs != last_rev:
                last_rev = revs
                ang, dist = latest
                zero = int((dist == 0).sum())
                far = int((dist > args.range * 1000).sum())
                near = int(((dist > 0) & (dist < args.min_range * 1000)).sum())
                m = (dist >= args.min_range * 1000) & (dist <= args.range * 1000)
                history.append(np.c_[np.radians(ang[m]), dist[m] / 1000.0])
                pts = np.vstack(history)
                sc.set_offsets(pts)

                room_line = "комната: нет данных"
                sides = []
                if not args.no_room:
                    xy = np.c_[pts[:, 1] * np.sin(pts[:, 0]), pts[:, 1] * np.cos(pts[:, 0])]
                    res = fit_room(xy, args.range, args.wall_bin, args.wall_pts)
                    if res is not None:
                        sides, size_u, size_v, bearing = res
                        if size_u is not None and size_v is not None:
                            room_line = (f"комната: {size_u:.2f} x {size_v:.2f} м, "
                                         f"стены под {bearing:.0f}° к оси 0°")
                        else:
                            room_line = f"стен найдено: {len(sides)} из 4"
                for i, line in enumerate(wall_lines):
                    if i < len(sides):
                        line.set_data(sides[i][0], sides[i][1])
                    else:
                        line.set_data([], [])

                title = (f"точек: {int(m.sum())}  нулевых: {zero}  "
                         f"ближе {args.min_range:g} м: {near}  дальше {args.range:g} м: {far}\n"
                         f"оборотов/с: {hz:.1f}  пакетов ok/bad: {ok}/{bad}")
                if not args.no_room:
                    title += "\n" + room_line
                ax.set_title(title)
            plt.pause(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        reader.stop()
        reader.join(timeout=2)
        ser.close()


if __name__ == "__main__":
    main()
