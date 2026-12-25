#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Round trip between the generated C and Python code: test_protocol.py PEER [ROUNDS]. PEER is the program built from peer.c."""
import dataclasses
import random
import struct
import subprocess
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
import gen_protocol                                                                  # noqa: E402
import rk_proto as rk                                                                # noqa: E402

SPEC, MSGS, PARAMS, SCHEMA = gen_protocol.load()
BY_ID = {m.id: m for m in MSGS}
FMT = gen_protocol.PYFMT


class Peer:
    def __init__(self, path):
        self.p = subprocess.Popen([path], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.version, self.schema = map(int, self.p.stdout.readline().split())

    def ask(self, line):
        self.p.stdin.write(line + '\n')
        self.p.stdin.flush()
        out = []
        while (row := self.p.stdout.readline().rstrip('\n')) != '.':
            assert row or self.p.poll() is None, 'the C side has stopped'
            out.append(row)
        return out


def raw(kind, value):
    """The bits of a value as the C side prints them."""
    data = struct.pack('<' + FMT[kind], value)
    return data[::-1].hex()


def dump(kind, msg):
    """The fields of a Python message in the text form of the C side."""
    out = []
    for f in BY_ID[kind].fields:
        v = getattr(msg, f.name)
        if f.kind == 'scalar':
            out.append(f'{f.name}={raw(f.type, v)}')
        elif f.kind == 'repeat':
            out += [f'{f.name}.{s.name}={raw(s.type, x)}' for item in v for s, x in zip(f.sub, item)]
        else:
            out += [f'{f.name}={raw(f.type, x)}' for x in v]
    return ' '.join(out)


def scalar(kind):
    """Random values with many limits among them. Floats are random bit patterns without signalling NaN, which Python cannot keep for f32."""
    n = gen_protocol.SIZE[kind]
    bits = random.choice((0, 1, 2 ** (8 * n) - 1, 2 ** (8 * n - 1), 2 ** (8 * n - 1) - 1, random.getrandbits(8 * n), random.getrandbits(8 * n)))
    data = bits.to_bytes(n, 'little')
    value = struct.unpack('<' + FMT[kind], data)[0]
    return 0.5 if value != value and struct.pack('<' + FMT[kind], value) != data else value


def message(kind):
    m, args = BY_ID[kind], {}
    for f in m.fields:
        if f.kind == 'scalar':
            args[f.name] = scalar(f.type)
        elif f.kind == 'tail':
            args[f.name] = random.choice((bytes, random.randbytes))(random.choice((0, 1, f.n, random.randrange(f.n + 1))))
        elif f.kind == 'repeat':
            args[f.name] = [tuple(scalar(s.type) for s in f.sub) for _ in range(f.n)]
        elif f.type == 'u8':
            args[f.name] = random.randbytes(f.n)
        else:
            args[f.name] = [scalar(f.type) for _ in range(f.n)]
    return rk.MESSAGES[kind](**args)


def frame(kind=None, seq=0, version=rk.VERSION):
    kind = kind or random.choice(MSGS).id
    msg = message(kind)
    return msg, rk.Frame(kind, seq, random.getrandbits(64), msg.pack(), random.randrange(16), version)


def test_vectors(peer, rounds):
    """Fixed values: the CRC check value, the example frame of software-integration.md, sizes, the schema of both sides."""
    assert zlib.crc32(b'123456789') == 0xCBF43926
    assert rk.Frame(0x51, 7, 0, rk.ChannelSet(5, 1).pack()).wire().hex() == '0451100701010101010101010705' + '01aad850a100'
    assert (peer.version, peer.schema) == (rk.VERSION, rk.SCHEMA) and rk.SCHEMA == SCHEMA
    for m in MSGS:
        assert len(rk.MESSAGES[m.id]().pack()) == m.fixed
    want = {'IMU': 32, 'GNSS_PVT': 88, 'GNSS_HEADING': 24, 'TIME_STATUS': 24, 'CAM_TRIG': 16, 'CHANNEL_SET': 2, 'TIME_RESP': 24, 'FW_BEGIN': 104}   # sizes of the draft
    assert {m.name: m.fixed for m in MSGS if m.name in want} == want
    return len(MSGS)


def test_python_to_c(peer, rounds):
    """Python encodes random messages. C must read the same fields and make the same bytes from them."""
    n = 0
    for _ in range(rounds):
        batch = [frame(m.id, i) for i, m in enumerate(MSGS)]
        rows = peer.ask('F ' + b''.join(f.wire() for _, f in batch).hex())
        assert rows[-1] == f'SUM {len(batch)} 0 0 0', rows[-1]
        for (msg, f), row in zip(batch, rows):
            head, fields, wire = row.split('|')
            assert head.split() == ['OK', str(f.type), str(f.seq), str(f.flags), str(f.time_ns)]
            assert fields.strip() == dump(f.type, msg), (f.type, fields, dump(f.type, msg))
            assert wire.strip() == f.wire().hex()
            n += 1
    return n


def test_c_to_python(peer, rounds):
    """C fills messages with random bits and encodes them. Python must read the same fields."""
    n = 0
    for i in range(rounds):
        for m in MSGS:
            seq, flags = random.randrange(65536), random.randrange(16)
            t, fields, wire = peer.ask(f'M {m.id} {seq} {flags}')[0].split('|')
            f = rk.Frame.from_wire(bytes.fromhex(wire.strip())[:-1])
            assert (f.type, f.seq, f.flags, f.time_ns) == (m.id, seq, flags, int(t))
            got, want = dump(m.id, f.message()).split(), fields.split()
            for a, b in zip(got, want, strict=True):
                if a != b:                                                            # a signalling NaN may have become a quiet one
                    v = struct.unpack('>f', bytes.fromhex(b.split('=')[1]))[0] if len(b.split('=')[1]) == 8 else 0.0
                    assert v != v, (a, b)
            n += 1
    return n


def test_stream(peer, rounds):
    """Damaged streams: changed, lost and added bytes, cut frames, noise. Both sides must accept the same frames and count the same, and never a wrong one."""
    n = accepted = 0
    for _ in range(rounds * 4):
        sent = [frame(seq=i)[1] for i in range(12)]
        parts = [bytearray(f.wire()) for f in sent]
        good, clean, cut = set(), [], False
        for f, p in zip(sent, parts):
            how = random.randrange(7)
            if how >= 5 and not cut:
                clean.append(f.wire())                                               # nothing touched it and the frame before has its end
            cut = how == 3
            if how == 0:
                p[random.randrange(len(p) - 1)] ^= 1 << random.randrange(8)
            elif how == 1:
                del p[random.randrange(len(p) - 1)]
            elif how == 2:
                p.insert(random.randrange(len(p) - 1), random.randrange(256))
            elif how == 3:
                del p[random.randrange(1, len(p)):]
            elif how == 4:
                p[:0] = random.randbytes(random.randrange(1, 400))
            elif how == 5:
                p[:0] = b'\0' * random.randrange(4)
            good.add(f.wire())
        stream = bytes(b''.join(parts))
        rx = rk.Receiver()
        got = rx.push(stream)
        rows = peer.ask('F ' + stream.hex())
        ok = [r for r in rows if r.startswith('OK')]
        assert [f.wire().hex() for f in got] == [r.split('|')[-1].strip() for r in ok]
        assert all(f.wire() in good for f in got) and set(clean) <= {f.wire() for f in got}
        assert rows[-1] == f'SUM {rx.good} {rx.damaged} {rx.other_version} {rx.lost}', (rows[-1], rx.good, rx.damaged, rx.other_version, rx.lost)
        n += len(sent)
        accepted += len(got)
    return f'{n} frames sent, {accepted} accepted, 0 wrong'


def test_single_bit(peer, rounds):
    """Every single bit error in one frame of each message must be found."""
    n = 0
    for m in MSGS:
        wire = frame(m.id)[1].wire()
        for i in range(8 * (len(wire) - 1)):
            bad = bytearray(wire)
            bad[i // 8] ^= 1 << i % 8
            assert not rk.Receiver().push(bad)
            n += 1
    for _ in range(rounds):                                                          # a sample of them on the C side
        wire = frame()[1].wire()
        i = random.randrange(8 * (len(wire) - 1))
        bad = bytearray(wire)
        bad[i // 8] ^= 1 << i % 8
        assert not [r for r in peer.ask('F ' + bad.hex()) if r.startswith('OK')]
    return n


def test_version(peer, rounds):
    """A frame of another version is dropped and counted apart, and the next frame still arrives."""
    for version in [v for v in range(16) if v != rk.VERSION]:
        other, own = frame(seq=5, version=version)[1], frame(seq=6)[1]
        rx = rk.Receiver()
        got = rx.push(other.wire() + own.wire())
        assert [f.seq for f in got] == [6] and (rx.good, rx.damaged, rx.other_version) == (1, 0, 1)
        rows = peer.ask('F ' + (other.wire() + own.wire()).hex())
        assert rows[0] == 'ERR -5' and rows[1].startswith('OK') and rows[2] == 'SUM 1 0 1 0', rows
        try:
            rk.Frame.from_wire(other.wire()[:-1])
        except rk.VersionError as e:
            assert e.frame.version == version and e.frame.type == other.type
        else:
            raise AssertionError('no VersionError')
    return 15


def test_growth(peer, rounds):
    """Extra bytes at the end are ignored, a payload that is too short is refused, an unknown message number harms nothing."""
    n = 0
    for m in MSGS:
        if m.tail or m.fixed + 4 > rk.PAYLOAD_MAX:
            continue
        msg = message(m.id)
        longer = rk.Frame(m.id, 0, 0, msg.pack() + b'\1\2\3\4')
        assert dump(m.id, longer.message()) == dump(m.id, msg)
        assert peer.ask('F ' + longer.wire().hex())[0].split('|')[1].strip() == dump(m.id, msg)
        short = rk.Frame(m.id, 0, 0, msg.pack()[:-1])
        assert peer.ask('F ' + short.wire().hex())[0].endswith('payload -2')
        try:
            short.message()
        except rk.ProtocolError:
            n += 1
    assert peer.ask('F ' + rk.Frame(0xEE, 0, 0, b'abc').wire().hex())[0].endswith('payload -100')
    return n


def test_can(peer, rounds):
    """CAN FD pieces: both sides cut the same way and join each other's pieces. Lost, doubled and swapped pieces never give a wrong frame."""
    n = 0
    for i in range(rounds * 4):
        f = frame(seq=random.randrange(65536))[1]
        board, down = random.choice((1, 2, 3)), random.random() < 0.5
        cut = rk.can_split(f, board, down)
        assert [f'{a}:{b.hex()}' for a, b in cut] == peer.ask(f'S {board} {int(down)} {f.wire().hex()}')
        assert all(len(b) in rk.FD_SIZES and a < 1 << 29 for a, b in cut)
        joiner = rk.CanJoiner(board, down)
        assert [j.wire() for a, b in cut if (j := joiner.push(a, b))] == [f.wire()]
        hurt = list(cut)
        for _ in range(random.randrange(3)):
            k = random.randrange(len(hurt)) if hurt else 0
            how = random.randrange(3)
            if hurt and how == 0:
                del hurt[k]
            elif hurt and how == 1:
                hurt.insert(k, hurt[k])
            elif len(hurt) > 1:
                hurt[k], hurt[k - 1] = hurt[k - 1], hurt[k]
        both = hurt + cut
        rows = peer.ask(f'J {board} {int(down)} ' + ' '.join(f'{a}:{b.hex()}' for a, b in both))
        got = [r.split('|')[-1].strip() for r in rows if r.startswith('OK')]
        assert got and set(got) == {f.wire().hex()}
        n += 1
    return n


def test_parameters(peer, rounds):
    """The raw bytes of every default survive the way through PARAM_SET."""
    for name, (ident, kind, default, low, high, *_) in rk.PARAMETERS.items():
        m = rk.ParamSet.unpack(rk.ParamSet(ident, 0, 0, rk.param_bits(kind, default)).pack())
        assert abs(rk.param_value(kind, m.value) - default) <= 1e-6 * abs(default) and low <= default <= high
    return len(rk.PARAMETERS)


def main():
    peer, rounds = Peer(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 100
    random.seed(20261225)
    for name, test in [(k, v) for k, v in globals().items() if k.startswith('test_')]:
        print(f'PASS {name[5:]:14} {test(peer, rounds)}')
    assert dataclasses.is_dataclass(rk.Info)
    peer.p.stdin.close()
    assert peer.p.wait() == 0, 'the C side ended with an error'


if __name__ == '__main__':
    main()
