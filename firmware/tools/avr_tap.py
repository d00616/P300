#!/usr/bin/env python3
"""Read-only tap of the AVR link of a P300-ESP32 module (AVR mode), decoded on the PC.

Opens a session with POST /api/avr/tap (admin token), connects to the TCP port the module opened for this address,
and prints every frame in both directions: commands XIAO -> AVR and messages AVR -> XIAO. Field names and message
types are read from firmware/lib/protocol.h, so the decoder follows protocol changes without edits.

  avr_tap.py p300.local                         live, token from ~/.config/p300/token
  avr_tap.py p300.local --raw tap.bin           also store the raw records (decode later with --read)
  avr_tap.py --read tap.bin --quiet             decode a stored stream
  --quiet hides the periodic traffic (PING, P300_READ / P300_REGS and their ACKs)

Record format: firmware/esp/main/tap.h. Only the standard library is used.
"""
import argparse
import json
import os
import re
import socket
import ssl
import struct
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
PROTOCOL_H = os.path.join(HERE, "..", "lib", "protocol.h")
CTYPES = {"uint8_t": "B", "int8_t": "b", "uint16_t": "H", "int16_t": "h", "uint32_t": "I", "int32_t": "i",
          "char": "c"}
QUIET = {"CMD_PING", "CMD_P300_READ", "MSG_P300_REGS"}
# fields shown with the name of an enum value: (struct, field) or field -> enum prefix
ENUM_FIELDS = {("msg_ack", "result"): "RES_", ("msg_ack", "ref_type"): "CMD_", ("msg_event", "code"): "EV_",
               ("msg_calibration", "result"): "CAL_RES_", "state": "STATE_", "kind": "CAL_KIND_",
               "psrc": "PSRC_", "pressure_source": "PSRC_", "bypass": "BYPASS_", "cal_status": "CAL_",
               ("cmd_get_config", "id"): "CFG_", ("cmd_set_config", "id"): "CFG_", ("msg_config", "id"): "CFG_",
               "level_source": "LEVEL_SRC_", "bypass_state": "BYPASS_", ("msg_pressure", "source"): "PSRC_",
               ("msg_co2_event", "code"): "CO2_EV_"}
# messages whose struct name does not follow from the type name (variable or header + data)
STRUCT_OF = {"MSG_NODE": "msg_node_hdr", "MSG_SCHEDULE": "program_entry"}


# ---------------------------------------------------------------- protocol.h
def strip_comments(s):
    s = re.sub(r"/\*.*?\*/", lambda m: "\n" * m.group(0).count("\n"), s, flags=re.S)
    return re.sub(r"//[^\n]*", "", s)


class Protocol:
    def __init__(self, path):
        raw = open(path, encoding="utf-8").read()
        src = strip_comments(raw)
        self.values = {}  # NAME -> int
        for body in re.findall(r"enum\s*\w*\s*\{(.*?)\}", src, flags=re.S):
            nxt = 0
            for item in body.split(","):
                item = item.strip()
                if not item:
                    continue
                m = re.match(r"(\w+)\s*(?:=\s*(.+))?$", item, flags=re.S)
                if not m:
                    continue
                nxt = int(m.group(2).strip(), 0) if m.group(2) else nxt
                self.values[m.group(1)] = nxt
                nxt += 1
        self.structs = {}  # name -> [(field, ctype, count)]
        for body, name in re.findall(r"typedef\s+struct\s+PROTO_PACKED\s*\{(.*?)\}\s*(\w+)\s*;", src, flags=re.S):
            fields = []
            for decl in body.split(";"):
                decl = " ".join(decl.split())
                m = re.match(r"(\w+)\s+(.+)$", decl)
                if not m:
                    continue
                for part in m.group(2).split(","):
                    a = re.match(r"(\w+)\s*(?:\[(\w+)\])?$", part.strip())
                    if a:
                        cnt = a.group(2)
                        cnt = int(cnt, 0) if cnt and cnt[0].isdigit() else self.values.get(cnt, 1) if cnt else 0
                        fields.append((a.group(1), m.group(1), cnt))
            self.structs[name] = fields
        self.version = self.values.get("PROTO_VERSION")
        m = re.search(r"#define\s+PROTO_VERSION\s+(\d+)", raw)
        if m:
            self.version = int(m.group(1))
        # type code -> (name, struct or None); a command's struct is named in the first word of its comment
        self.types = {}
        for name, val in self.values.items():
            if not (name.startswith("CMD_") or name.startswith("MSG_")):
                continue
            st = name.lower() if name.lower() in self.structs else STRUCT_OF.get(name)
            if st is None:
                m = re.search(r"\b" + name + r"\s*=\s*[^,]+,\s*/\*\s*(\w+)", raw)
                if m and m.group(1) in self.structs:
                    st = m.group(1)
            self.types[val] = (name, st)
        self.by_value = {}  # prefix -> {value: name}

    def enum_name(self, prefix, v):
        tbl = self.by_value.get(prefix)
        if tbl is None:
            tbl = self.by_value[prefix] = {}
            for n, x in self.values.items():
                if n.startswith(prefix) and not n.startswith(prefix + "F_"):
                    tbl.setdefault(x, n[len(prefix):])
        return tbl.get(v)

    def decode(self, sname, data):
        """fields of struct sname from data (a shorter payload ends the decode: variable length frames)"""
        out, pos = {}, 0
        for field, ctype, cnt in self.structs.get(sname, []):
            if ctype in self.structs:  # nested struct (or array of them)
                size = self.size(ctype)
                items = []
                for _ in range(cnt or 1):
                    if pos + size > len(data):
                        break
                    items.append(self.decode(ctype, data[pos:pos + size]))
                    pos += size
                if items:
                    out[field] = items if cnt else items[0]
                continue
            fmt = CTYPES.get(ctype)
            if fmt is None:
                break
            size = struct.calcsize("<" + fmt)
            if cnt:
                n = min(cnt, (len(data) - pos) // size)
                if n <= 0:
                    break
                vals = list(struct.unpack_from("<%d%s" % (n, fmt), data, pos))
                pos += n * size
                if ctype == "char":
                    out[field] = b"".join(vals).split(b"\0")[0].decode("latin-1")
                elif ctype == "uint8_t":
                    out[field] = bytes(vals).hex()
                else:
                    out[field] = vals
            else:
                if pos + size > len(data):
                    break
                v = struct.unpack_from("<" + fmt, data, pos)[0]
                pos += size
                prefix = ENUM_FIELDS.get((sname, field)) or ENUM_FIELDS.get(field)
                nm = self.enum_name(prefix, v) if prefix else None
                if field == "faults":  # bit n = fault code n
                    nm = ",".join(self.enum_name("FAULT_", b) or str(b) for b in range(32) if v >> b & 1) or None
                out[field] = "%d(%s)" % (v, nm) if nm else v
        if pos < len(data):
            out["_rest"] = data[pos:].hex()
        return out

    def size(self, sname):
        total = 0
        for _, ctype, cnt in self.structs.get(sname, []):
            s = self.size(ctype) if ctype in self.structs else struct.calcsize("<" + CTYPES.get(ctype, "B"))
            total += s * (cnt or 1)
        return total


# ---------------------------------------------------------------- frames
def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class FrameParser:
    """byte stream -> (type, seq, payload); resynchronises on 0xA5 like lib/proto.c"""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(0xA5)
            if i < 0:
                self.buf.clear()
                break
            if i:
                del self.buf[:i]
            if len(self.buf) < 2:
                break
            n = self.buf[1]
            if n > 200:
                del self.buf[0]
                continue
            if len(self.buf) < n + 6:
                break
            fr = bytes(self.buf[:n + 6])
            if crc16(fr[1:4 + n]) == fr[4 + n] | fr[5 + n] << 8:
                out.append((fr[2], fr[3], fr[4:4 + n]))
                del self.buf[:n + 6]
            else:
                self.bad += 1
                del self.buf[0]
        return out


class Printer:
    def __init__(self, proto, quiet, as_json):
        self.p = proto
        self.quiet = quiet
        self.json = as_json
        self.parsers = {0: FrameParser(), 1: FrameParser()}
        self.quiet_seq = set()  # SEQ of hidden commands, their ACK is hidden as well

    def record(self, wall, dir_, ms, data):
        if dir_ == 2:
            self.line(wall, ms, "--", "LOST", None, {"records": struct.unpack("<I", data[:4])[0]})
            return
        if dir_ == 3:
            self.line(wall, ms, "--", "INFO", None, {"text": data.decode("latin-1")})
            return
        for typ, seq, pl in self.parsers[dir_].feed(data):
            name, st = self.p.types.get(typ, ("0x%02X" % typ, None))
            fields = self.p.decode(st, pl) if st else ({"payload": pl.hex()} if pl else {})
            if self.quiet:
                if dir_ == 1 and name in QUIET:
                    self.quiet_seq.add(seq)
                    continue
                if name in QUIET:
                    continue
                if name == "MSG_ACK" and len(pl) >= 3 and pl[0] in self.quiet_seq and pl[2] == 0:
                    self.quiet_seq.discard(pl[0])
                    continue
            self.line(wall, ms, "->" if dir_ == 1 else "<-", name, seq, fields)

    def line(self, wall, ms, arrow, name, seq, fields):
        ts = time.strftime("%H:%M:%S", time.localtime(wall)) + ".%03d" % int((wall % 1) * 1000)
        if self.json:
            print(json.dumps({"t": ts, "ms": ms, "dir": arrow, "type": name, "seq": seq, **fields}), flush=True)
        else:
            txt = " ".join("%s=%s" % (k, v) for k, v in fields.items())
            print("%s %10d %s %-22s %s" % (ts, ms, arrow, name, txt), flush=True)


def records(stream_read):
    """yields (dir, ms, data) from the record stream (tap.h)"""
    buf = bytearray()
    while True:
        chunk = stream_read()
        if not chunk:
            return
        buf += chunk
        while True:
            i = buf.find(0xD5)
            if i < 0:
                buf.clear()
                break
            if i:
                del buf[:i]
            if len(buf) < 7:
                break
            n = buf[6]
            if len(buf) < 7 + n:
                break
            dir_ = buf[1]
            ms = struct.unpack_from("<I", buf, 2)[0]
            data = bytes(buf[7:7 + n])
            del buf[:7 + n]
            if dir_ <= 3:
                yield dir_, ms, data


# ---------------------------------------------------------------- session
def open_session(host, token, ca):
    ctx = ssl.create_default_context(cafile=ca) if ca else ssl._create_unverified_context()
    req = urllib.request.Request("https://%s/api/avr/tap" % host, data=b"mode=ro", method="POST",
                                 headers={"Authorization": "Bearer " + token,
                                          "Content-Type": "application/x-www-form-urlencoded"})
    with urllib.request.urlopen(req, context=ctx, timeout=10) as r:
        return json.loads(r.read())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("host", nargs="?", help="module address (name or IPv4)")
    ap.add_argument("--token-file", default=os.path.expanduser("~/.config/p300/token"),
                    help="admin token of the module (default ~/.config/p300/token)")
    ap.add_argument("--ca", help="CA certificate of the module (/api/ca.crt); without it TLS is not verified")
    ap.add_argument("--raw", help="also append the raw records to this file")
    ap.add_argument("--read", help="decode a stored raw file instead of connecting")
    ap.add_argument("--quiet", action="store_true", help="hide PING, P300_READ / P300_REGS and their ACKs")
    ap.add_argument("--json", action="store_true", help="one JSON object per frame")
    ap.add_argument("--protocol", default=PROTOCOL_H, help="protocol.h to decode with")
    a = ap.parse_args()
    proto = Protocol(a.protocol)
    pr = Printer(proto, a.quiet, a.json)

    if a.read:
        f = open(a.read, "rb")
        for dir_, ms, data in records(lambda: f.read(4096)):
            pr.record(time.time(), dir_, ms, data)  # the file has no wall clock: see the ms column
        return

    if not a.host:
        ap.error("host or --read expected")
    token = open(a.token_file).read().strip()
    s = open_session(a.host, token, a.ca)
    token = None
    addr = socket.getaddrinfo(a.host, s["port"], socket.AF_INET, socket.SOCK_STREAM)[0][4]
    c = socket.create_connection(addr, timeout=10)
    c.sendall(s["token"].encode() + b"\n")
    c.settimeout(None)
    raw = open(a.raw, "ab") if a.raw else None
    print("# tap %s:%d, decoder protocol %s" % (addr[0], s["port"], proto.version), file=sys.stderr, flush=True)

    def rd():
        d = c.recv(4096)
        if raw and d:
            raw.write(d)
            raw.flush()
        return d

    try:
        for dir_, ms, data in records(rd):
            if dir_ == 3 and b"proto" in data:
                v = int(data.split(b"proto")[1])
                if v != proto.version:
                    print("# warning: module speaks protocol %d, decoder has %s" % (v, proto.version),
                          file=sys.stderr, flush=True)
            pr.record(time.time(), dir_, ms, data)
    except KeyboardInterrupt:
        pass
    print("# session ended", file=sys.stderr)


if __name__ == "__main__":
    main()
