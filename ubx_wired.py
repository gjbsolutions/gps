import time, struct, ujson
from machine import UART

# ---------- ΡΥΘΜΙΣΕΙΣ ----------
DISABLE_NMEA = True   # σβήνει τα NMEA ώστε στα 9600 baud να περνάνε γρηγορότερα τα UBX

uart = UART(1, baudrate=9600, bits=8, parity=None, stop=1,
            tx=21, rx=20, timeout=100, rxbuf=2048)

st = {'n': 0, 'sv': [], 'hw': None, 'sol': None, 'stat': None,
      'pos': None, 'dop': None, 'clk': None, 'vel': None, 'ver': None,
      'll': None, 'err': ''}
stats = {}  # svid -> [sum, count, max]


# ---------- UBX ----------
def ck(d):
    a = b = 0
    for x in d:
        a = (a + x) & 255
        b = (b + a) & 255
    return bytes((a, b))


def send(c, i, pl=b''):
    n = len(pl)
    p = bytes((0xB5, 0x62, c, i, n & 255, n >> 8)) + pl
    uart.write(p + ck(p[2:]))


def poll(c, i, tmo=1500):
    while uart.any():
        uart.read()
    send(c, i)
    buf = bytearray()
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < tmo:
        d = uart.read()
        if d:
            buf.extend(d)
        while True:
            p = buf.find(b'\xb5\x62')
            if p < 0:
                if buf[-1:] != b'\xb5':
                    buf = bytearray()
                break
            if p > 0:
                buf = buf[p:]
            if len(buf) < 6:
                break
            n = buf[4] | (buf[5] << 8)
            if len(buf) < n + 8:
                break
            pkt = bytes(buf[:n + 8])
            if pkt[-2:] != ck(pkt[2:-2]):
                buf = buf[2:]
                continue
            buf = buf[n + 8:]
            if pkt[2] == c and pkt[3] == i:
                return pkt[6:-2]
        time.sleep_ms(5)
    return None


def s(b):
    return bytes(b).decode('ascii', 'ignore').strip('\x00')


# ---------- ΜΗΝΥΜΑΤΑ ----------
def j_ver():
    p = poll(0x0A, 0x04)
    if p and len(p) >= 40:
        st['ver'] = [s(p[:30]), s(p[30:40])]


def j_hw():
    p = poll(0x0A, 0x09)
    if not p or len(p) != 68:
        return
    noise, agc = struct.unpack_from('<HH', p, 16)
    st['hw'] = {'noise': noise, 'agc': agc, 'ant': p[20], 'pwr': p[21],
                'jam': p[53], 'flags': p[22]}


def j_sv():
    p = poll(0x01, 0x30)
    if not p or len(p) < 8:
        return
    out = []
    for i in range(p[4]):
        o = 8 + i * 12
        if o + 12 > len(p):
            break
        sv, fl, q, cno = p[o + 1], p[o + 2], p[o + 3], p[o + 4]
        el = struct.unpack_from('<b', p, o + 5)[0]
        az = struct.unpack_from('<h', p, o + 6)[0]
        if el < -90:
            el = az = None
        a = stats.setdefault(sv, [0, 0, 0])
        if cno:
            a[0] += cno
            a[1] += 1
            a[2] = max(a[2], cno)
        sysn = 'GPS' if sv <= 32 else ('SBAS' if 120 <= sv <= 158 else 'SV')
        avg = round(a[0] / a[1], 1) if a[1] else None
        out.append([sv, sysn, el, az, cno, fl & 1, q & 7, fl,
                    avg, a[2] if a[1] else None])
    out.sort(key=lambda r: (-r[4], r[0]))
    st['sv'] = out


def j_sol():
    p = poll(0x01, 0x06)
    if not p or len(p) != 52:
        return
    fix = p[10]
    pacc = struct.unpack_from('<I', p, 24)[0]
    st['sol'] = {'fix': fix, 'ok': p[11] & 1, 'nsv': p[47],
                 'pdop': struct.unpack_from('<H', p, 44)[0] / 100,
                 'pacc': pacc / 100 if fix >= 2 else None}


def j_stat():
    p = poll(0x01, 0x03)
    if not p or len(p) != 16:
        return
    ttff, up = struct.unpack_from('<II', p, 8)
    st['stat'] = {'fix': p[4], 'ok': p[5] & 1, 'ttff': ttff, 'up': up}


def j_pos():
    p = poll(0x01, 0x02)
    if not p or len(p) != 28:
        return
    lon, lat, h, msl, ha, va = struct.unpack_from('<iiiiII', p, 4)
    fixed = st['sol'] and st['sol']['fix'] >= 2
    st['pos'] = {'lat': lat / 1e7, 'lon': lon / 1e7, 'alt': h / 1000,
                 'msl': msl / 1000, 'ha': ha / 1000, 'va': va / 1000}
    st['ll'] = [lat / 1e7, lon / 1e7] if fixed else None


def j_dop():
    p = poll(0x01, 0x04)
    if p and len(p) == 18:
        st['dop'] = [v / 100 for v in struct.unpack_from('<7H', p, 4)]


def j_clk():
    p = poll(0x01, 0x22)
    if p and len(p) == 20:
        st['clk'] = list(struct.unpack_from('<iiII', p, 4))


def j_vel():
    p = poll(0x01, 0x12)
    if p and len(p) == 36:
        vn, ve, vd, sp, gs, hd, sa, ca = struct.unpack_from('<iiiiiiII', p, 4)
        st['vel'] = {'vn': vn / 100, 've': ve / 100, 'vd': vd / 100,
                     'sp': sp / 100, 'gs': gs / 100, 'hd': hd / 1e5,
                     'sa': sa / 100, 'ca': ca / 1e5}


FAST = (j_hw, j_sv, j_sol, j_stat, j_pos, j_dop)
SLOW = (j_clk, j_vel)


# ---------- ΕΞΟΔΟΣ ΜΕΣΩ USB ----------
def main():
    if DISABLE_NMEA:
        for i in range(6):
            send(0x06, 0x01, bytes((0xF0, i, 0)))
            time.sleep_ms(100)
    j_ver()

    while True:
        jobs = FAST + (SLOW if st['n'] % 5 == 0 else ())
        for fn in jobs:
            try:
                fn()
            except Exception as e:
                st['err'] = fn.__name__ + ': ' + str(e)
        st['n'] += 1
        print(ujson.dumps(st))   # μία γραμμή JSON ανά κύκλο


main()
