#!/usr/bin/env python3
"""gait_check.py — проверка и экспорт файлов записи системы анализа походки.

Формат описан в docs/FORMAT.md. Поддерживаются версии 1, 2 и 3 (little-endian, CRC-16/CCITT-FALSE).
Версия 3 сама описывает свои типы кадров (таблица в заголовке): кадры незнакомых типов пропускаются корректно,
поэтому новые типы кадров не ломают этот анализатор.

Использование:
    gait_check.py FILE.bin                 отчёт; код возврата 0 — файл целый, 1 — есть нарушения
    gait_check.py FILE.bin --csv OUTDIR    дополнительно mpu.csv, mpu_wide.csv и adxl.csv
    gait_check.py FILE.bin --csv OUTDIR --relative
                                           в mpu.csv добавить кватернион относительно N-позы
                                           (v1: N-поза из заголовка; v2/v3: первый достоверный кватернион датчика)

Важно для анализа:
  * Невалидные отсчёты MPU (valid = 0) в CSV — ПУСТЫЕ ячейки, а не нули.
  * time_us кадра M — момент тика 200 Гц. Пакет DMP получен в пределах предыдущего периода тика (до 5 мс раньше).
  * Время отсчётов ADXL восстанавливается линейной регрессией по непрерывным участкам (без потерь и overrun):
    t = t0 + i·T, где T — фактический период датчика на этом участке (генератор ADXL345 имеет свой допуск).
  * При ODR 3200 Гц младший бит отсчёта ADXL345 всегда 0 (даташит) — это норма.

Только стандартная библиотека Python 3.
"""
import argparse
import csv
import math
import os
import struct
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

HEADER_LEN = 512
Q30 = float(1 << 30)
TICK_US_DEFAULT = 5000
ADXL_ODR_NOMINAL = 3200.0
ADXL_MAX_ENTRIES = 33

KIND_M, KIND_A, KIND_END = 1, 2, 3
CHIP = {0: "MPU6500", 1: "MPU6050"}
MPU_STATE = {0: "нет", 1: "исправен", 2: "отказ"}
FAULT = {0: "-", 1: "NO_RESP", 2: "BAD_WHO", 3: "TYPE", 4: "DMP_INIT", 5: "PKT_LEN", 6: "BUS", 7: "DESYNC", 8: "NO_EMD"}
CLK = {0: "HSI", 1: "HSE", 2: "не переключено"}
MODE = {0: "MPU + ADXL", 1: "только MPU", 2: "только ADXL"}
END_REASON = {0: "кнопка / конец теста", 1: "ошибка карты", 2: "карта заполнена", 3: "низкий заряд"}


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, без отражения, xorout 0. Контроль '123456789' → 0x29B1."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


assert crc16(b"123456789") == 0x29B1


# ----------------------------------------------------------------------------------------------- описание формата
@dataclass
class FrameType:
    sync: bytes          # 2 байта
    base_len: int        # полная длина кадра без элементов (с синхрословом и CRC)
    count_off: int       # смещение байта-счётчика элементов; 0xFF — длина постоянная
    item_len: int
    kind: int

    def length(self, buf: bytes, pos: int) -> Optional[int]:
        if self.count_off == 0xFF:
            return self.base_len
        if pos + self.count_off >= len(buf):
            return None
        return self.base_len + self.item_len * buf[pos + self.count_off]


LEGACY_TYPES = [FrameType(b"\xAA\x55", 125, 0xFF, 0, KIND_M), FrameType(b"\xAA\x56", 12, 8, 6, KIND_A),
                FrameType(b"EN", 92, 0xFF, 0, KIND_END)]


@dataclass
class MpuDesc:
    bus: int
    addr: int
    segment: int
    type: str
    who: int
    mode: int = 0
    state: int = 1
    rate_hz: int = 200
    accel_fsr_g: int = 2
    gyro_fsr_dps: int = 2000
    lpf_hz: int = 0
    mount: List[int] = field(default_factory=list)

    @property
    def acc_lsb_per_g(self) -> float:
        return 32768.0 / self.accel_fsr_g

    @property
    def gyro_lsb_per_dps(self) -> float:
        return 32768.0 / self.gyro_fsr_dps


@dataclass
class Header:
    ok: bool = False
    problems: List[str] = field(default_factory=list)
    version: int = 0
    n_mpu: int = 0
    mode: Optional[int] = None
    fw_version: Optional[int] = None
    clk_src: Optional[int] = None
    sysclk_hz: Optional[int] = None
    tick_us: int = TICK_US_DEFAULT
    start_fattime: int = 0
    mpu: List[MpuDesc] = field(default_factory=list)
    npose_q: List[List[float]] = field(default_factory=list)       # только v1
    adxl: dict = field(default_factory=dict)
    frame_types: List[FrameType] = field(default_factory=list)


@dataclass
class MFrame:
    tick: int          # развёрнутый (монотонный)
    state: int
    event: int
    valid: int
    time_us: int       # развёрнутое
    sensors: list      # 4 × (q[4] float, a[3] int, g[3] int)
    npk: List[int]     # v3: младшие 4 бита — прочитано, старшие — осталось в FIFO; v1/v2: пусто
    st: List[int]      # v3: состояние/отказ датчика; v1/v2: пусто


@dataclass
class AFrame:
    seq: int           # развёрнутый
    t_irq: int         # развёрнутый
    n: int
    flags: int
    samples: list      # n × (x, y, z)


@dataclass
class Report:
    header: Header
    m: List[MFrame] = field(default_factory=list)
    a: List[AFrame] = field(default_factory=list)
    end: Optional[dict] = None
    bad_bytes: int = 0
    bad_runs: int = 0
    unknown_frames: Dict[str, int] = field(default_factory=dict)
    problems: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)
    stats: dict = field(default_factory=dict)
    adxl_time: List[float] = field(default_factory=list)   # время каждого отсчёта ADXL, мкс (по порядку в файле)
    adxl_seg: List[int] = field(default_factory=list)      # номер непрерывного участка каждого отсчёта

    @property
    def ok(self) -> bool:
        return not self.problems


# ----------------------------------------------------------------------------------------------- заголовок
def fattime_str(v: int) -> str:
    if not v:
        return "не задано"
    y, mo, d = 1980 + (v >> 25), (v >> 21) & 15, (v >> 16) & 31
    h, mi, s = (v >> 11) & 31, (v >> 5) & 63, (v & 31) * 2
    return f"{y:04d}-{mo:02d}-{d:02d} {h:02d}:{mi:02d}:{s:02d}"


def parse_header(buf: bytes) -> Header:
    h = Header()
    if len(buf) < HEADER_LEN:
        h.problems.append("файл короче заголовка")
        return h
    b = buf[:HEADER_LEN]
    if b[0:4] != b"GAIT":
        h.problems.append("нет сигнатуры GAIT")
    if crc16(b[:510]) != struct.unpack_from("<H", b, 510)[0]:
        h.problems.append("CRC заголовка не совпала")
    h.version = b[4]
    h.n_mpu = b[5]
    if h.version == 1:
        _parse_header_v1(b, h)
    elif h.version == 2:
        _parse_header_v2(b, h)
    elif h.version == 3:
        _parse_header_v3(b, h)
    else:
        h.problems.append(f"неизвестная версия формата {h.version}")
        h.frame_types = LEGACY_TYPES
    if h.adxl.get("present") and h.adxl.get("devid") != 0xE5:
        h.problems.append(f"DEVID ADXL345 = 0x{h.adxl['devid']:02X}, ожидалось 0xE5")
    h.ok = not h.problems
    return h


def _adxl_defaults(pres, devid, bw, dfmt, fifo, inte, mount) -> dict:
    return dict(present=bool(pres), devid=devid, bw_rate=bw, data_format=dfmt, fifo_ctl=fifo, int_enable=inte,
                mount=mount, watermark=fifo & 0x1F, odr_hz=ADXL_ODR_NOMINAL, range_g=16, lsb_per_g=256.0)


def _parse_header_v1(b: bytes, h: Header) -> None:
    """v1: с N-позой и калибровкой (прежняя прошивка)."""
    for i in range(4):
        bus, addr, seg, typ, who, _ = struct.unpack_from("6B", b, 6 + 6 * i)
        h.mpu.append(MpuDesc(bus, addr, seg, CHIP.get(typ, "?"), who, mount=list(struct.unpack_from("9b", b, 30 + 9 * i))))
        h.npose_q.append([v / Q30 for v in struct.unpack_from("<4i", b, 66 + 16 * i)])
    h.adxl = _adxl_defaults(*struct.unpack_from("6B", b, 178), list(struct.unpack_from("9b", b, 184)))
    h.frame_types = LEGACY_TYPES


def _parse_header_v2(b: bytes, h: Header) -> None:
    """v2: без N-позы; ADXL с байта 66, режим записи — байт 81. Диапазоны не записаны: ±2 g, ±2000 °/с."""
    for i in range(4):
        bus, addr, seg, typ, who, _ = struct.unpack_from("6B", b, 6 + 6 * i)
        h.mpu.append(MpuDesc(bus, addr, seg, CHIP.get(typ, "?"), who, mount=list(struct.unpack_from("9b", b, 30 + 9 * i))))
    h.adxl = _adxl_defaults(*struct.unpack_from("6B", b, 66), list(struct.unpack_from("9b", b, 72)))
    h.mode = b[81]
    h.frame_types = LEGACY_TYPES


def _parse_header_v3(b: bytes, h: Header) -> None:
    hl = struct.unpack_from("<H", b, 6)[0]
    if hl != HEADER_LEN:
        h.problems.append(f"длина заголовка {hl}, ожидалось {HEADER_LEN}")
    h.fw_version = struct.unpack_from("<I", b, 8)[0]
    h.mode, h.clk_src = b[12], b[13]
    h.sysclk_hz, h.tick_us, h.start_fattime = struct.unpack_from("<III", b, 16)
    for i in range(4):
        o = 32 + 32 * i
        bus, addr, seg, typ, who, mode, state, _ = struct.unpack_from("8B", b, o)
        rate, afsr, gfsr, lpf = struct.unpack_from("<4H", b, o + 8)
        h.mpu.append(MpuDesc(bus, addr, seg, CHIP.get(typ, "?"), who, mode, state, rate, afsr or 2, gfsr or 2000, lpf,
                             list(struct.unpack_from("9b", b, o + 16))))
    o = 160
    pres, devid, bw, dfmt, fifo, inte, wm, _ = struct.unpack_from("8B", b, o)
    odr, rng, lsb, _ = struct.unpack_from("<4H", b, o + 8)
    h.adxl = dict(present=bool(pres), devid=devid, bw_rate=bw, data_format=dfmt, fifo_ctl=fifo, int_enable=inte,
                  watermark=wm, odr_hz=float(odr or ADXL_ODR_NOMINAL), range_g=rng, lsb_per_g=float(lsb or 256),
                  mount=list(struct.unpack_from("9b", b, o + 16)))
    n = b[192]
    for k in range(min(n, 16)):
        s0, s1, base, cnt_off, item, kind, _ = struct.unpack_from("<BBHBBBB", b, 196 + 8 * k)
        h.frame_types.append(FrameType(bytes([s0, s1]), base, cnt_off, item, kind))
    if not any(t.kind == KIND_M for t in h.frame_types):
        h.problems.append("в таблице типов кадров нет кадра M")


# ----------------------------------------------------------------------------------------------- разбор кадров
def _unwrap(prev: Optional[int], cur: int, mod: int) -> int:
    """Развёртка циклического счётчика: монотонное значение, ближайшее к предыдущему."""
    if prev is None:
        return cur
    d = (cur - (prev % mod)) % mod
    if d > mod // 2:
        d -= mod
    return prev + d


def _decode_m(fr: bytes, version: int, prev_tick, prev_time) -> MFrame:
    tick16, state, event, valid, t32 = struct.unpack_from("<HBBBI", fr, 2)
    step = 30 if version >= 3 else 28
    sens, npk, st = [], [], []
    for i in range(4):
        o = 11 + step * i
        q = [v / Q30 for v in struct.unpack_from("<4i", fr, o)]
        a = list(struct.unpack_from("<3h", fr, o + 16))
        g = list(struct.unpack_from("<3h", fr, o + 22))
        sens.append((q, a, g))
        if version >= 3:
            npk.append(fr[o + 28])
            st.append(fr[o + 29])
    return MFrame(_unwrap(prev_tick, tick16, 1 << 16), state, event, valid, _unwrap(prev_time, t32, 1 << 32), sens, npk, st)


def _decode_end(b: bytes) -> dict:
    u32 = lambda o: struct.unpack_from("<I", b, o)[0]
    e = dict(
        reason=b[4], m_written=u32(6), a_written=u32(10), m_dropped=u32(14), a_dropped=u32(18),
        fifo_resets=list(struct.unpack_from("<4I", b, 22)), empty_ticks=list(struct.unpack_from("<4I", b, 38)),
        dropped_pkts=list(struct.unpack_from("<4I", b, 54)), bus_err=list(struct.unpack_from("<4H", b, 70)),
        mpu_fail=list(b[78:82]), adxl_overrun=u32(82), spi_err=struct.unpack_from("<H", b, 86)[0], adxl_fail=b[88])
    if len(b) >= 128 and b[5] >= 3:
        e.update(ticks_missed=u32(90), tick_slips=u32(94), cycle_overruns=u32(98), adxl_samples=u32(102),
                 adxl_wdt_kicks=u32(106), sd_write_max_ms=struct.unpack_from("<H", b, 110)[0],
                 qm_peak=struct.unpack_from("<H", b, 112)[0], qa_peak=struct.unpack_from("<H", b, 114)[0],
                 t_start_us=u32(116), t_stop_us=u32(120), uart_dropped=struct.unpack_from("<H", b, 124)[0])
    return e


def parse_file(path: str) -> Report:
    with open(path, "rb") as f:
        buf = f.read()
    rep = Report(header=parse_header(buf))
    h = rep.header
    rep.problems += [f"заголовок: {p}" for p in h.problems]
    types = h.frame_types or LEGACY_TYPES
    by_sync = {t.sync: t for t in types}
    pos, n = HEADER_LEN, len(buf)
    prev_tick = prev_time = prev_seq = prev_tirq = None
    in_bad = False
    while pos < n:
        t = by_sync.get(buf[pos:pos + 2])
        if t is not None:
            ln = t.length(buf, pos)
            if t.kind == KIND_A and ln is not None and buf[pos + t.count_off] > ADXL_MAX_ENTRIES:
                ln = None
            if ln is not None and pos + ln <= n:
                fr = buf[pos:pos + ln]
                if crc16(fr[:-2]) == struct.unpack_from("<H", fr, ln - 2)[0] and \
                        (t.kind != KIND_END or fr[:4] == b"ENDF"):
                    in_bad = False
                    if t.kind == KIND_M:
                        mf = _decode_m(fr, h.version, prev_tick, prev_time)
                        rep.m.append(mf)
                        prev_tick, prev_time = mf.tick, mf.time_us
                    elif t.kind == KIND_A:
                        seq16, t32 = struct.unpack_from("<HI", fr, 2)
                        cnt, flags = fr[8], fr[9]
                        seq = _unwrap(prev_seq, seq16, 1 << 16)
                        tirq = _unwrap(prev_tirq, t32, 1 << 32)
                        smp = [struct.unpack_from("<3h", fr, 10 + 6 * k) for k in range(cnt)]
                        rep.a.append(AFrame(seq, tirq, cnt, flags, smp))
                        prev_seq, prev_tirq = seq, tirq
                    elif t.kind == KIND_END:
                        rep.end = _decode_end(fr)
                        if pos + ln != n:
                            rep.problems.append(f"после итогового блока {n - pos - ln} лишних байт")
                        pos = n
                        break
                    else:
                        key = fr[:2].hex()
                        rep.unknown_frames[key] = rep.unknown_frames.get(key, 0) + 1
                    pos += ln
                    continue
        # ничего не подошло: пропустить байт и искать следующее синхрослово
        if not in_bad:
            rep.bad_runs += 1
            in_bad = True
        rep.bad_bytes += 1
        pos += 1
    analyze(rep)
    return rep


# ----------------------------------------------------------------------------------------------- анализ
def _linfit(xs: List[float], ys: List[float]) -> Tuple[float, float]:
    """Наименьшие квадраты y = a + b·x. Возвращает (a, b)."""
    nn = len(xs)
    mx, my = sum(xs) / nn, sum(ys) / nn
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        return my, 0.0
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return my - b * mx, b


def adxl_timing(rep: Report) -> None:
    """Время каждого отсчёта ADXL: регрессия t_irq кадра ↔ номер его последнего отсчёта на непрерывном участке.
    Участок прерывается на разрыве seq (кадр потерян), флаге overrun (отсчёты потеряны в датчике) и ошибке SPI.
    Обработчик ставит t_irq в начале чтения FIFO, когда последний прочитанный отсчёт уже готов, поэтому
    постоянная задержка входит в t0 участка, а период T — фактический период генератора датчика."""
    segs: List[List[AFrame]] = []
    for fr in rep.a:
        if not segs or fr.seq != segs[-1][-1].seq + 1 or (fr.flags & 0x03):
            segs.append([])
        segs[-1].append(fr)

    fits: List[Optional[Tuple[float, float, float, int]]] = []     # (t0, T, макс. отклонение, точек) или None
    for sg in segs:
        xs, ys, c = [], [], 0
        for fr in sg:
            c += fr.n
            if fr.n:
                xs.append(float(c - 1))
                ys.append(float(fr.t_irq))
        if len(xs) >= 10:
            t0, T = _linfit(xs, ys)
            res = max(abs(y - (t0 + T * x)) for x, y in zip(xs, ys))
            fits.append((t0, T, res, len(xs)))
        else:
            fits.append(None)

    nominal_T = 1e6 / rep.header.adxl.get("odr_hz", ADXL_ODR_NOMINAL)
    good = [(ft[3], ft[1]) for ft in fits if ft and ft[1] > 0]
    T_glob = (sum(c * T for c, T in good) / sum(c for c, _ in good)) if good else nominal_T
    rep.stats["adxl_T_us"] = T_glob
    rep.stats["adxl_odr_hz"] = 1e6 / T_glob
    rep.stats["adxl_segments"] = len(segs)
    rep.stats["adxl_fit_resid_max_us"] = max((ft[2] for ft in fits if ft), default=0.0)

    times: List[float] = []
    seg_ids: List[int] = []
    for si, (sg, ft) in enumerate(zip(segs, fits)):
        if ft and ft[1] > 0:
            t0, T = ft[0], ft[1]
        else:                                    # короткий участок: общий период, привязка к последнему кадру
            T = T_glob
            total = sum(fr.n for fr in sg)
            last = next((fr for fr in reversed(sg) if fr.n), None)
            t0 = (last.t_irq - T * (total - 1)) if last else 0.0
        i = 0
        for fr in sg:
            for _ in range(fr.n):
                times.append(t0 + T * i)
                seg_ids.append(si)
                i += 1
    rep.adxl_time, rep.adxl_seg = times, seg_ids


def analyze(rep: Report) -> None:
    st, h = rep.stats, rep.header
    if rep.bad_bytes:
        rep.problems.append(f"пропущено {rep.bad_bytes} байт в {rep.bad_runs} местах: кадры с неверной CRC или мусор")
    if rep.unknown_frames:
        rep.notes.append(f"кадры незнакомых типов пропущены: {rep.unknown_frames}")
    mode = h.mode
    want_m = mode in (None, 0, 1)
    want_a = mode in (None, 0, 2)

    # --- кадры M ---
    if rep.m:
        ticks = [f.tick for f in rep.m]
        gaps = [(ticks[i], ticks[i + 1] - ticks[i] - 1) for i in range(len(ticks) - 1) if ticks[i + 1] - ticks[i] != 1]
        lost = sum(g for _, g in gaps if g > 0)
        dup = sum(1 for _, g in gaps if g < 0)
        st.update(m_frames=len(rep.m), m_lost_by_tick=lost, m_gaps=len(gaps))
        if lost:
            rep.problems.append(f"потеряно кадров M по номеру тика: {lost} (разрывов: {len(gaps)})")
        if dup:
            rep.problems.append(f"повторов/возвратов номера тика: {dup}")
        span_ticks = ticks[-1] - ticks[0]
        span_us = rep.m[-1].time_us - rep.m[0].time_us
        st["m_duration_s"] = span_us / 1e6
        if span_ticks > 0 and span_us > 0:
            st["tick_rate_hz"] = span_ticks / (span_us / 1e6)
            nominal = 1e6 / h.tick_us
            if abs(st["tick_rate_hz"] / nominal - 1.0) > 0.01:
                rep.problems.append(f"частота тиков {st['tick_rate_hz']:.2f} Гц отличается от {nominal:.0f} Гц "
                                    "более чем на 1 % (ФТ-1.2)")
        nfr = len(rep.m)
        st["valid_ratio"] = [sum(1 for f in rep.m if (f.valid >> i) & 1) / nfr for i in range(4)]
        st["states"] = {s: sum(1 for f in rep.m if f.state == s) for s in sorted({f.state for f in rep.m})}
        bad_state = [s for s in st["states"] if s not in (2, 3, 5)]
        if bad_state:
            rep.problems.append(f"недопустимые коды состояния в кадрах M: {bad_state}")
        st["events"] = [(f.tick, f.event) for f in rep.m if f.event]
        for i, v in enumerate(st["valid_ratio"]):
            present = i < len(h.mpu) and h.mpu[i].state == 1
            if present and v < 0.95:
                rep.problems.append(f"MPU{i}: достоверных отсчётов {v * 100:.1f} % (< 95 %)")
        if h.version >= 3 and span_us > 0:
            # фактическая частота пакетов DMP: сколько пакетов прочитано из FIFO за запись
            st["dmp_rate_hz"] = [sum(f.npk[i] & 15 for f in rep.m) / (span_us / 1e6) for i in range(4)]
            st["dmp_extra_pkts"] = [sum(max((f.npk[i] & 15) - 1, 0) for f in rep.m) for i in range(4)]
            st["fifo_backlog_max"] = [max(f.npk[i] >> 4 for f in rep.m) for i in range(4)]
            st["sensor_fail_frames"] = [sum(1 for f in rep.m if (f.st[i] & 3) == 2) for i in range(4)]
        bad_q = 0
        for f in rep.m:
            for i in range(4):
                if (f.valid >> i) & 1:
                    nrm = math.sqrt(sum(x * x for x in f.sensors[i][0]))
                    if not (0.9 < nrm < 1.1):
                        bad_q += 1
        st["bad_quat_norm"] = bad_q
        if bad_q:
            rep.notes.append(f"кватернионов с нормой вне 0,9…1,1: {bad_q}")
        sat = [0, 0, 0, 0]
        for f in rep.m:
            for i in range(4):
                if (f.valid >> i) & 1 and any(abs(x) >= 32767 for x in f.sensors[i][1]):
                    sat[i] += 1
        st["acc_saturated"] = sat
        if any(sat):
            fsr = [m.accel_fsr_g for m in h.mpu]
            rep.notes.append(f"акселерометр MPU в насыщении (кадров по датчикам {sat}, диапазон ±{fsr} g): "
                             "пики обрезаны")
    elif want_m:
        rep.problems.append("в файле нет ни одного кадра M")

    # --- кадры A ---
    if rep.a:
        seqs = [f.seq for f in rep.a]
        gaps = [(seqs[i], seqs[i + 1] - seqs[i] - 1) for i in range(len(seqs) - 1) if seqs[i + 1] - seqs[i] != 1]
        lost = sum(g for _, g in gaps if g > 0)
        st.update(a_frames=len(rep.a), a_lost_by_seq=lost)
        if lost:
            rep.problems.append(f"потеряно кадров A по seq: {lost} (≈ {lost * h.adxl.get('watermark', 16)} отсчётов)")
        st["adxl_samples"] = sum(f.n for f in rep.a)
        st["adxl_n_hist"] = {k: sum(1 for f in rep.a if f.n == k) for k in sorted({f.n for f in rep.a})}
        span = rep.a[-1].t_irq - rep.a[0].t_irq
        if span > 0:
            # с учётом потерянных кадров: отсчёты между первым и последним кадром (потерянные — по watermark)
            n_between = sum(f.n for f in rep.a[1:]) + lost * h.adxl.get("watermark", 16)
            st["adxl_rate_incl_lost_hz"] = n_between / (span / 1e6)
        adxl_timing(rep)
        dev = st["adxl_odr_hz"] / h.adxl.get("odr_hz", ADXL_ODR_NOMINAL) - 1.0
        st["adxl_odr_dev_pct"] = dev * 100.0
        if abs(dev) > 0.05:
            rep.notes.append(f"фактический ODR ADXL345 {st['adxl_odr_hz']:.1f} Гц отличается от номинала на {dev * 100:.1f} % "
                             "(допуск генератора датчика документом не нормируется)")
        st["adxl_overrun_frames"] = sum(1 for f in rep.a if f.flags & 1)
        st["adxl_spierr_frames"] = sum(1 for f in rep.a if f.flags & 2)
        st["adxl_empty_frames"] = sum(1 for f in rep.a if f.flags & 4)
        if st["adxl_spierr_frames"]:
            rep.problems.append(f"кадров A с флагом ошибки SPI: {st['adxl_spierr_frames']}")
        if st["adxl_overrun_frames"]:
            rep.problems.append(f"кадров A с флагом overrun (отсчёты потеряны в FIFO датчика): {st['adxl_overrun_frames']}")
        odd = sum(1 for f in rep.a for s in f.samples for v in s if v & 1)
        if odd and h.adxl.get("bw_rate", 0) & 0x0F == 0x0F:
            rep.notes.append(f"при 3200 Гц младший бит ADXL345 должен быть 0, а нечётных значений {odd}: проверьте обмен")
    elif want_a and h.adxl.get("present"):
        rep.problems.append("ADXL345 заявлен в заголовке, но кадров A нет")

    # --- итоговый блок ---
    if rep.end is None:
        rep.problems.append("нет итогового блока: запись прервана (питание/карта) — данные до последней секунды целы")
    else:
        e = rep.end
        if e["m_written"] != len(rep.m):
            rep.problems.append(f"итоговый блок: M записано {e['m_written']}, найдено {len(rep.m)}")
        if e["a_written"] != len(rep.a):
            rep.problems.append(f"итоговый блок: A записано {e['a_written']}, найдено {len(rep.a)}")
        if e["m_dropped"] or e["a_dropped"]:
            rep.problems.append(f"прошивка отбросила кадры из-за переполнения очереди: M {e['m_dropped']}, A {e['a_dropped']}")
        if any(e["mpu_fail"]):
            rep.problems.append(f"отказы MPU по итоговому блоку: {[FAULT.get(x, x) for x in e['mpu_fail']]}")
        if e["adxl_fail"]:
            rep.problems.append(f"отказ ADXL345 по итоговому блоку: код {e['adxl_fail']}")
        if e["reason"] != 0:
            rep.problems.append(f"сеанс завершён не по кнопке: {END_REASON.get(e['reason'], e['reason'])}")
        for i in range(4):
            if e["fifo_resets"][i] or e["bus_err"][i]:
                rep.notes.append(f"MPU{i}: сбросов FIFO {e['fifo_resets'][i]}, ошибок шины {e['bus_err'][i]}")
        if e.get("cycle_overruns"):
            rep.notes.append(f"циклов опроса MPU, не уложившихся в тик: {e['cycle_overruns']}")
        if e.get("adxl_wdt_kicks"):
            rep.notes.append(f"сторож ADXL перезапускал поток: {e['adxl_wdt_kicks']} раз")
        if "m_lost_by_tick" in st and st["m_lost_by_tick"] and not e["m_dropped"]:
            rep.notes.append("разрывы tick без отброшенных кадров очереди: обработчик тика не успевал (ticks_missed)")


# ----------------------------------------------------------------------------------------------- CSV
def qmul(a, b):
    return [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]]


def qconj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def _sensor_cells(rep: Report, fr: MFrame, i: int) -> List[str]:
    """Значения датчика i в физических единицах; пустые строки, если отсчёт недостоверен."""
    if not (fr.valid >> i) & 1:
        return [""] * 10
    q, a, g = fr.sensors[i]
    d = rep.header.mpu[i] if i < len(rep.header.mpu) else MpuDesc(0, 0, i, "?", 0)
    return ([f"{x:.9f}" for x in q] + [f"{x / d.acc_lsb_per_g:.5f}" for x in a] +
            [f"{x / d.gyro_lsb_per_dps:.3f}" for x in g])


def export_csv(rep: Report, outdir: str, relative: bool = False) -> None:
    os.makedirs(outdir, exist_ok=True)
    h = rep.header
    t0 = rep.m[0].time_us if rep.m else (rep.adxl_time[0] if rep.adxl_time else 0)
    v3 = h.version >= 3

    # Длинный формат: строка на датчик на тик
    with open(os.path.join(outdir, "mpu.csv"), "w", newline="") as f:
        w = csv.writer(f)
        head = ["tick", "time_us", "time_s", "sensor", "segment", "valid", "qw", "qx", "qy", "qz", "ax_g", "ay_g", "az_g",
                "gx_dps", "gy_dps", "gz_dps", "pkts_read", "pkts_left", "sensor_state", "fault", "frame_state", "event"]
        if relative:
            head += ["rw", "rx", "ry", "rz"]
        w.writerow(head)
        ref: Dict[int, List[float]] = {}
        if relative and h.npose_q:
            ref = {i: q for i, q in enumerate(h.npose_q)}
        for fr in rep.m:
            for i in range(4):
                v = (fr.valid >> i) & 1
                seg = h.mpu[i].segment if i < len(h.mpu) else i
                row = [fr.tick, fr.time_us, f"{(fr.time_us - t0) / 1e6:.6f}", i, seg, v] + _sensor_cells(rep, fr, i)
                if v3:
                    row += [fr.npk[i] & 15, fr.npk[i] >> 4, MPU_STATE.get(fr.st[i] & 3, fr.st[i] & 3),
                            FAULT.get(fr.st[i] >> 4, fr.st[i] >> 4)]
                else:
                    row += ["", "", "", ""]
                row += [fr.state, fr.event]
                if relative:
                    if v:
                        q = fr.sensors[i][0]
                        ref.setdefault(i, q)
                        row += [f"{x:.9f}" for x in qmul(qconj(ref[i]), q)]
                    else:
                        row += [""] * 4
                w.writerow(row)

    # Широкий формат: строка на тик, датчики рядом (удобно сравнивать левую и правую ногу)
    with open(os.path.join(outdir, "mpu_wide.csv"), "w", newline="") as f:
        w = csv.writer(f)
        names = ["qw", "qx", "qy", "qz", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps"]
        head = ["tick", "time_us", "time_s", "frame_state", "event"]
        for i in range(4):
            head += [f"s{i}_valid"] + [f"s{i}_{n}" for n in names]
        w.writerow(head)
        for fr in rep.m:
            row = [fr.tick, fr.time_us, f"{(fr.time_us - t0) / 1e6:.6f}", fr.state, fr.event]
            for i in range(4):
                row += [(fr.valid >> i) & 1] + _sensor_cells(rep, fr, i)
            w.writerow(row)

    with open(os.path.join(outdir, "adxl.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["seq", "k", "index", "t_us", "time_s", "segment", "x_g", "y_g", "z_g", "x_raw", "y_raw", "z_raw", "flags"])
        lsb = h.adxl.get("lsb_per_g", 256.0)
        idx = 0
        for fr in rep.a:
            for k, (x, y, z) in enumerate(fr.samples):
                t = rep.adxl_time[idx] if idx < len(rep.adxl_time) else float("nan")
                sg = rep.adxl_seg[idx] if idx < len(rep.adxl_seg) else -1
                w.writerow([fr.seq, k, idx, f"{t:.1f}", f"{(t - t0) / 1e6:.6f}", sg, f"{x / lsb:.4f}", f"{y / lsb:.4f}",
                            f"{z / lsb:.4f}", x, y, z, fr.flags])
                idx += 1


# ----------------------------------------------------------------------------------------------- отчёт
def print_report(rep: Report, path: str) -> None:
    h, s = rep.header, rep.stats
    print(f"Файл: {path}")
    extra = ""
    if h.version >= 3:
        fw = h.fw_version or 0
        extra = (f"; прошивка {fw >> 16}.{(fw >> 8) & 255}.{fw & 255}; ядро {h.sysclk_hz / 1e6:.0f} МГц "
                 f"({CLK.get(h.clk_src, h.clk_src)}); начало {fattime_str(h.start_fattime)}")
    print(f"Заголовок: {'ОК' if h.ok else 'ОШИБКА'}; версия {h.version}; режим: {MODE.get(h.mode, '?')}{extra}")
    for i, m in enumerate(h.mpu):
        print(f"  MPU{i}: {m.type} I2C{m.bus}/0x{m.addr:02X}, сегмент {m.segment}, {MPU_STATE.get(m.state, m.state)}; "
              f"{m.rate_hz} Гц, ±{m.accel_fsr_g} g, ±{m.gyro_fsr_dps} °/с" + (f", ФНЧ {m.lpf_hz} Гц" if m.lpf_hz else ""))
    a = h.adxl
    print(f"  ADXL345: {'есть' if a.get('present') else 'нет'}, DEVID=0x{a.get('devid', 0):02X}, BW_RATE=0x{a.get('bw_rate', 0):02X}, "
          f"DATA_FORMAT=0x{a.get('data_format', 0):02X}, FIFO_CTL=0x{a.get('fifo_ctl', 0):02X}, "
          f"{a.get('odr_hz', 0):.0f} Гц, {a.get('lsb_per_g', 0):.0f} LSB/g")
    if "m_frames" in s:
        print(f"Кадров M: {s['m_frames']} ({s.get('m_duration_s', 0):.2f} с); потеряно по тику: {s['m_lost_by_tick']}; "
              f"частота тика: {s.get('tick_rate_hz', float('nan')):.3f} Гц; состояния: {s['states']}")
        print("  Доля valid по датчикам: " + ", ".join(f"{v * 100:.2f} %" for v in s["valid_ratio"]))
        if "dmp_rate_hz" in s:
            print("  Фактическая частота пакетов DMP, Гц: " + ", ".join(f"{v:.2f}" for v in s["dmp_rate_hz"]))
            print(f"  Лишних пакетов (отброшены старые, ФТ-1.2): {s['dmp_extra_pkts']}; макс. остаток в FIFO: "
                  f"{s['fifo_backlog_max']}; кадров с датчиком в отказе: {s['sensor_fail_frames']}")
        if s["events"]:
            print(f"  События (тик, код): {s['events']}")
    if "a_frames" in s:
        print(f"Кадров A: {s['a_frames']}; отсчётов: {s['adxl_samples']}; потеряно по seq: {s['a_lost_by_seq']}; "
              f"n по кадрам: {s['adxl_n_hist']}")
        print(f"  Фактический ODR (регрессия по непрерывным участкам): {s['adxl_odr_hz']:.2f} Гц "
              f"({s['adxl_odr_dev_pct']:+.2f} % от номинала); участков: {s['adxl_segments']}; "
              f"макс. отклонение меток от прямой: {s['adxl_fit_resid_max_us']:.0f} мкс")
        if "adxl_rate_incl_lost_hz" in s:
            print(f"  Частота с учётом потерянных кадров: {s['adxl_rate_incl_lost_hz']:.1f} Гц")
    if rep.end:
        e = rep.end
        print(f"Итоговый блок: причина — {END_REASON.get(e['reason'], e['reason'])}; M {e['m_written']}, A {e['a_written']}, "
              f"отброшено M {e['m_dropped']} A {e['a_dropped']}")
        if "ticks_missed" in e:
            print(f"  тиков пропущено {e['ticks_missed']}, циклов прервано {e['cycle_overruns']}, ADXL отсчётов "
                  f"{e['adxl_samples']}, сторож {e['adxl_wdt_kicks']}, SD макс {e['sd_write_max_ms']} мс, "
                  f"пик очередей M {e['qm_peak']} Б / A {e['qa_peak']} Б")
    for n in rep.notes:
        print("Замечание:", n)
    for p in rep.problems:
        print("НАРУШЕНИЕ:", p)
    print("РЕЗУЛЬТАТ:", "файл целый" if rep.ok else "есть нарушения")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Проверка и экспорт файлов записи (docs/FORMAT.md)")
    ap.add_argument("file")
    ap.add_argument("--csv", metavar="DIR", help="каталог для mpu.csv, mpu_wide.csv и adxl.csv")
    ap.add_argument("--relative", action="store_true", help="добавить кватернион относительно N-позы в mpu.csv")
    args = ap.parse_args(argv)
    rep = parse_file(args.file)
    print_report(rep, args.file)
    if args.csv:
        export_csv(rep, args.csv, args.relative)
        print(f"CSV записаны в {args.csv}")
    return 0 if rep.ok else 1


if __name__ == "__main__":
    sys.exit(main())
