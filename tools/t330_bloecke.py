#!/usr/bin/env python3
"""Dekodiert alle M-Bus-Bloecke des T330 aus dem Log (dump_records: true).

Aufruf: t330_bloecke.py logdatei   (Zeilen mit "RAW <offset> <hex>")
"""
import re
import sys

UNITS = {0x06: ("Energie", 1, "kWh"), 0x14: ("Volumen", 0.01, "m3"),
         0x22: ("Einschaltzeit", 1, "h"), 0x26: ("Betriebszeit", 1, "h"),
         0x2D: ("Leistung", 0.1, "kW"), 0x3B: ("Durchfluss", 0.001, "m3/h"),
         0x5A: ("Vorlauf", 0.1, "C"), 0x5E: ("Ruecklauf", 0.1, "C"),
         0x62: ("Spreizung", 0.1, "K"), 0x6D: ("Zeitpunkt", 1, ""),
         0x70: ("Mittelungsdauer", 1, "s"), 0x71: ("Mittelungsdauer", 1, "min"),
         0x74: ("Aktivitaetsdauer", 1, "s"), 0x78: ("Fabriknummer", 1, "")}
LENGTH = {0: 0, 1: 1, 2: 2, 3: 3, 4: 4, 5: 4, 6: 6, 7: 8, 8: 0, 9: 1, 10: 2, 11: 3, 12: 4, 14: 6}
FUNCTION = ("", "max", "min", "Fehler")


def timestamp(value):
    year = 2000 + (((value >> 21) & 7) | (((value >> 28) & 15) << 3))
    month, day = (value >> 24) & 15, (value >> 16) & 31
    if not (1 <= month <= 12 and day):
        return "-"
    return f"{year}-{month:02}-{day:02} {(value >> 8) & 31:02}:{value & 63:02}"


def records(data):
    pos = 0
    while pos < len(data):
        dif = data[pos]
        pos += 1
        if dif in (0x0F, 0x1F):
            yield {"rest": data[pos - 1:].hex()}
            return
        if dif == 0x2F:
            continue
        storage, tariff, sub, n, ext = (dif >> 6) & 1, 0, 0, 0, dif & 0x80
        while ext:
            dife = data[pos]
            pos += 1
            storage += (dife & 15) << (1 + 4 * n)
            tariff += ((dife >> 4) & 3) << (2 * n)
            sub += ((dife >> 6) & 1) << n
            ext, n = dife & 0x80, n + 1
        vif = data[pos]
        pos += 1
        ext, vifes = vif & 0x80, []
        while ext:
            vifes.append(data[pos])
            ext = data[pos] & 0x80
            pos += 1
        name, scale, unit = UNITS.get(vif & 0x7F, (f"VIF {vif:02X}", 1, ""))
        if vif & 0x7F == 0x7C:  # Text-Einheit, Zeichen in umgekehrter Reihenfolge gesendet
            size = data[pos]
            name = "Code " + data[pos + 1:pos + 1 + size].decode("latin-1")
            pos += 1 + size
        field = dif & 15
        if field == 13:  # variable Laenge
            size = data[pos]
            pos += 1
        else:
            size = LENGTH[field]
        raw = data[pos:pos + size]
        if len(raw) < size:
            yield {"rest": data[pos:].hex()}
            return
        pos += size
        if 9 <= field <= 14 and field != 13:
            digits = raw[::-1].hex()
            value = int(digits) if digits.isdigit() else digits
        else:
            value = int.from_bytes(raw, "little")
        is_time = vif & 0x7F == 0x6D or any(e & 0x7A == 0x6A for e in vifes) \
            or (name.startswith("Code ") and field == 4 and value > 0xFFFFFF)
        if is_time:
            shown = timestamp(value) if value else "-"
            name = name if name.startswith(("Zeitpunkt", "Code")) else "Zeitpunkt " + name
        elif isinstance(value, int) and vif & 0x7F != 0x78:
            shown = f"{round(value * scale, 3):g} {unit}".strip()
        else:
            shown = str(value)
        yield {"storage": storage, "tariff": tariff, "sub": sub,
               "function": FUNCTION[(dif >> 4) & 3], "name": name, "value": shown}


def frames(stream):
    pos = 0
    while pos + 6 <= len(stream):
        if stream[pos] != 0x68 or stream[pos + 3] != 0x68 or stream[pos + 1] != stream[pos + 2]:
            pos += 1
            continue
        size = stream[pos + 1]
        body = stream[pos + 4:pos + 4 + size]
        ok = len(body) == size and pos + 5 + size < len(stream) \
            and sum(body) & 255 == stream[pos + 4 + size] and stream[pos + 5 + size] == 0x16
        yield pos, body, ok
        pos += size + 6


def main():
    chunks = {}
    for line in open(sys.argv[1], encoding="utf-8"):
        match = re.search(r"RAW (\d{4}) ([0-9A-F]+)", line)
        if match:
            chunks[int(match[1])] = bytes.fromhex(match[2])
    stream = bytearray()
    for offset in sorted(chunks):
        if offset != len(stream):
            sys.exit(f"Luecke im Log bei Byte {len(stream)}")
        stream += chunks[offset]
    print(f"{len(stream)} Bytes")
    for number, (_, body, ok) in enumerate(frames(stream), 1):
        print(f"\n## Block {number} ({len(body)} Byte, Pruefsumme {'ok' if ok else 'FALSCH'})")
        for r in records(body[15:]):
            if "rest" in r:
                print(f"  Herstellerdaten/Rest: {r['rest']}")
            else:
                print(f"  st={r['storage']} tar={r['tariff']} su={r['sub']} {r['function']:6} "
                      f"{r['name']}: {r['value']}")


if __name__ == "__main__":
    main()
