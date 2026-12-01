
from machine import UART
import time
import struct

# ==========================================
# NEO-6M-0-001 / ROM 7.03 DIAGNOSTIC
# ESP32 UART2: TX=17, RX=16
# ==========================================

uart = UART(
    1,
    baudrate=9600,
    bits=8,
    parity=None,
    stop=1,
    tx=18,
    rx=17,
    timeout=100
)

SYNC = b'\xB5\x62'


# ==========================================
# UBX CHECKSUM
# ==========================================

def checksum(data):
    a = 0
    b = 0

    for x in data:
        a = (a + x) & 255
        b = (b + a) & 255

    return bytes([a, b])


# ==========================================
# SEND UBX POLL
# ==========================================

def poll(cls, msgid, payload=b''):

    length = len(payload)

    packet = bytes([
        0xB5, 0x62,
        cls, msgid,
        length & 255,
        length >> 8
    ]) + payload

    packet += checksum(packet[2:])

    uart.write(packet)

    print("\nTX:", packet.hex(' ').upper())


# ==========================================
# RECEIVE SPECIFIC UBX MESSAGE
# ==========================================

def receive(cls, msgid, timeout_ms=2000):

    start = time.ticks_ms()
    buf = bytearray()

    while time.ticks_diff(
        time.ticks_ms(), start
    ) < timeout_ms:

        if uart.any():

            d = uart.read()

            if d:
                buf.extend(d)

        pos = buf.find(SYNC)

        if pos < 0:

            if len(buf) > 0 and buf[-1] == 0xB5:
                buf = bytearray([0xB5])
            else:
                buf = bytearray()

        else:

            if pos > 0:
                buf = bytearray(buf[pos:])

            if len(buf) >= 6:

                size = buf[4] | (buf[5] << 8)
                total = size + 8

                if len(buf) >= total:

                    packet = bytes(buf[:total])
                    buf = bytearray(buf[total:])

                    if packet[-2:] != checksum(
                        packet[2:-2]
                    ):
                        print("Bad checksum")
                        continue

                    if packet[2] == cls and packet[3] == msgid:

                        print("RX:", packet.hex(' ').upper())

                        return packet[6:-2]

        time.sleep_ms(5)

    print("TIMEOUT:", hex(cls), hex(msgid))
    return None


# ==========================================
# MON-VER
# ==========================================

def read_version():

    print("\n========== MON-VER ==========")

    poll(0x0A, 0x04)
    p = receive(0x0A, 0x04)

    if p is None:
        return

    print("Payload length:", len(p))

    if len(p) >= 40:

        print("SW:", p[:30].decode(
            'ascii', 'ignore').strip('\x00'))

        print("HW:", p[30:40].decode(
            'ascii', 'ignore').strip('\x00'))

    if len(p) >= 70:

        print("ROM:", p[40:70].decode(
            'ascii', 'ignore').strip('\x00'))

    if len(p) < 70:
        print("NOTE: Short MON-VER response")


# ==========================================
# MON-HW
# ==========================================

def read_hardware():

    print("\n========== MON-HW ==========")

    poll(0x0A, 0x09)
    p = receive(0x0A, 0x09)

    if p is None:
        return

    if len(p) != 68:
        print("Unexpected payload length:", len(p))
        return

    noise = struct.unpack_from('<H', p, 16)[0]
    agc = struct.unpack_from('<H', p, 18)[0]

    ant_status = p[20]
    ant_power = p[21]

    flags = p[22]
    jam = p[53]

    statuses = {
        0: "INIT",
        1: "UNKNOWN",
        2: "OK",
        3: "SHORT",
        4: "OPEN"
    }

    powers = {
        0: "OFF",
        1: "ON",
        2: "UNKNOWN"
    }

    print("Noise/MS       :", noise)
    print("AGC count      :", agc, "/ 8191")
    print("Antenna status :", statuses.get(
        ant_status, "UNKNOWN"))
    print("Antenna power  :", powers.get(
        ant_power, "UNKNOWN"))
    print("Hardware flags :", hex(flags))
    print("CW Jam indicator:", jam, "/ 255")


# ==========================================
# NAV-SVINFO
# ==========================================

def read_satellites():

    print("\n========== NAV-SVINFO ==========")

    poll(0x01, 0x30)
    p = receive(0x01, 0x30)

    if p is None:
        return

    if len(p) < 8:
        return

    itow = struct.unpack_from('<I', p, 0)[0]
    channels = p[4]
    chip_gen = (p[5] >> 3) & 0x03

    print("iTOW:", itow, "ms")
    print("Channels:", channels)
    print("Chip generation:", chip_gen)

    print("\nCH | SV | C/N0 | EL | AZ | PR residual | Used")

    for i in range(channels):

        o = 8 + i * 12

        if o + 12 > len(p):
            break

        ch = p[o]
        sv = p[o + 1]
        flags = p[o + 2]
        quality = p[o + 3]

        cno = p[o + 4]
        elev = struct.unpack_from('<b', p, o + 5)[0]
        azim = struct.unpack_from('<h', p, o + 6)[0]

        prres = struct.unpack_from('<i', p, o + 8)[0]

        used = bool(flags & 0x01)

        print(
            ch, "|",
            sv, "|",
            cno, "dB-Hz |",
            elev, "deg |",
            azim, "deg |",
            prres / 100, "m |",
            used
        )

        print("   Signal quality:", quality & 7)


# ==========================================
# NAV-POSLLH
# ==========================================


def read_position():

    print("\n========== NAV-POSLLH ==========")

    poll(0x01, 0x02)
    p = receive(0x01, 0x02)

    if p is None or len(p) != 28:
        return

    lon, lat, height, msl, hacc, vacc = \
        struct.unpack_from('<iiiiII', p, 4)

    print("Latitude :", lat / 1e7)
    print("Longitude:", lon / 1e7)
    print("Altitude :", height / 1000, "m")
    print("MSL      :", msl / 1000, "m")

    if hacc == 0xFFFFFFFF:
        print("H Accuracy: INVALID")
    else:
        print("H Accuracy:", hacc / 1000, "m")

    if vacc == 0xFFFFFFFF:
        print("V Accuracy: INVALID")
    else:
        print("V Accuracy:", vacc / 1000, "m")



# ==========================================
# NAV-STATUS
# ==========================================

def read_status():

    print("\n========== NAV-STATUS ==========")

    poll(0x01, 0x03)
    p = receive(0x01, 0x03)

    if p is None or len(p) != 16:
        return

    fix = p[4]
    flags = p[5]

    fix_names = {
        0: "NO FIX",
        1: "DEAD RECKONING",
        2: "2D FIX",
        3: "3D FIX",
        4: "GPS + DR",
        5: "TIME ONLY"
    }

    print("Fix:", fix_names.get(fix, "UNKNOWN"))
    print("Fix valid:", bool(flags & 1))

    ttff = struct.unpack_from('<I', p, 8)[0]
    uptime = struct.unpack_from('<I', p, 12)[0]

    print("Time to first fix:", ttff, "ms")
    print("Uptime:", uptime, "ms")


# ==========================================
# NAV-DOP
# ==========================================

def read_dop():

    print("\n========== NAV-DOP ==========")

    poll(0x01, 0x04)
    p = receive(0x01, 0x04)

    if p is None or len(p) != 18:
        return

    names = [
        "GDOP", "PDOP", "TDOP",
        "VDOP", "HDOP", "NDOP", "EDOP"
    ]

    for i, name in enumerate(names):

        value = struct.unpack_from(
            '<H', p, 4 + i * 2
        )[0]

        print(name, ":", value / 100)


# ==========================================
# NAV-SOL
# ==========================================

def read_solution():

    print("\n========== NAV-SOL ==========")

    poll(0x01, 0x06)
    p = receive(0x01, 0x06)

    if p is None or len(p) != 52:
        return

    fix = p[10]
    flags = p[11]

    num_sv = p[47]

    pdop = struct.unpack_from('<H', p, 44)[0]

    print("GPS Fix:", fix)
    print("GPS Fix OK:", bool(flags & 1))
    print("Satellites used:", num_sv)
    print("PDOP:", pdop / 100)


# ==========================================
# NAV-CLOCK
# ==========================================

def read_clock():

    print("\n========== NAV-CLOCK ==========")

    poll(0x01, 0x22)
    p = receive(0x01, 0x22)

    if p is None or len(p) != 20:
        return

    bias = struct.unpack_from('<i', p, 4)[0]
    drift = struct.unpack_from('<i', p, 8)[0]

    tacc = struct.unpack_from('<I', p, 12)[0]
    facc = struct.unpack_from('<I', p, 16)[0]

    print("Clock bias :", bias, "ns")
    print("Clock drift:", drift, "ns/s")
    print("Time accuracy:", tacc, "ns")
    print("Frequency accuracy:", facc, "ps/s")


# ==========================================
# NAV-VELNED
# ==========================================

def read_velocity():

    print("\n========== NAV-VELNED ==========")

    poll(0x01, 0x12)
    p = receive(0x01, 0x12)

    if p is None or len(p) != 36:
        return

    vn, ve, vd, speed, gs, heading = \
        struct.unpack_from('<iiiiii', p, 4)

    sacc = struct.unpack_from('<I', p, 28)[0]
    cacc = struct.unpack_from('<I', p, 32)[0]

    print("North velocity:", vn / 100, "m/s")
    print("East velocity :", ve / 100, "m/s")
    print("Down velocity :", vd / 100, "m/s")
    print("3D speed      :", speed / 100, "m/s")
    print("Ground speed  :", gs / 100, "m/s")
    print("Heading       :", heading / 1e5, "deg")
    print("Speed accuracy:", sacc / 100, "m/s")
    print("Course accuracy:", cacc / 1e5, "deg")



# ==========================================
# MAIN
# ==========================================

def main():

    print("\n")
    print("********************************")
    print(" UBLOX NEO-6M DIAGNOSTIC")
    print(" Firmware 7.03")
    print("********************************")

    # Flush old data
    while uart.any():
        uart.read()

    read_version()
    read_hardware()
    read_satellites()
    read_position()
    read_status()
    read_dop()
    read_solution()
    read_clock()
    read_velocity()

    print("\n********************************")
    print(" DIAGNOSTIC COMPLETED")
    print("********************************")


main()

