#!/usr/bin/env python3
"""Independent Python reference SBC encoder + decoder (test-vector generator).

Implements the Bluetooth Low Complexity Subband Codec from the A2DP
specification Appendix B (frame format / bit allocation / quantization /
filterbanks) and draft-ietf-payload-rtp-sbc-04 Sec. 3 (frame header layout),
used to generate the vectors in sbc_vectors.h for the C decoder tests in
test_suite.c.  The C decoder and this script are independent implementations
of the same spec formulas; agreement between them (plus spot checks against
FFmpeg's SBC codec during development) is the correctness evidence.

Synthesis filterbank (decoder), per channel, direct convolution form:
    y[b*M+p] = sum_{lag=0..9} sum_k S_k[b-lag] * g_k[lag*M+p]
    g_k[t]   = D[t] * cos(pi/M * (k+1/2) * (t - 3M/2)),   t = 0..10M-1
where S_k are dequantized subband samples, M = 4 or 8 subbands, and D is the
spec synthesis-window prototype sequence (D[t] = D[10M-t], D[0] = 0).

Analysis filterbank (encoder), per channel:
    S_k[b]   = sum_{u=0..10M-1} x[b*M - 9M + u] * a_k[u]
    a_k[u]   = (D[10M-1-u]/M) * cos(pi/M * (k+1/2) * (u - (3M/2 - 1)))
i.e. the same prototype window time-reversed and scaled by 1/M (the spec
analysis window is the synthesis window reversed; this form was verified
bit-exact at the quantized subband-sample level against FFmpeg's encoder).

D values: integer numerators D_INT[t] = round(D[t] * 8192) of the A2DP
Appendix B synthesis window coefficients.  Magnitudes match the fixed-point
window tables in Google's libsbc (sbc_synthesize window, lag-major order);
signs follow the modulation convention above and were fixed by
impulse-response extraction through FFmpeg's decoder.  Full-frame decodes
with these tables match FFmpeg's decoder within 2 LSB.

Dequantization (decoder):  S = ((2*code + 1)/levels - 1) * 2^(sf+1),
levels = 2^bits - 1 (S = 0 when bits = 0).  Quantization (encoder) is the
inverse with round-to-nearest, clamped to [0, levels].
Scale factor: floor(log2(max_b |S_b|)) (0 when the max is < 1), i.e. the
largest sf whose dequantization range +/-2^(sf+1) covers the peak sample.

CRC-8: polynomial x^8 + x^4 + x^3 + x^2 + 1 (0x1D), init 0x0F, MSB-first
over header bytes 1-2, joint-stereo bits and scale-factor bits.

Usage:
    python3 tests/sbc_ref.py            # regenerate tests/sbc_vectors.h
    python3 tests/sbc_ref.py --check    # regenerate to stdout, diff header
"""

import math
import os
import sys

# ---------------------------------------------------------------------------
# Spec constants
# ---------------------------------------------------------------------------

# Loudness bit-allocation offsets (A2DP spec App. B): [freq][subband],
# freq: 0=16k, 1=32k, 2=44.1k, 3=48k.
OFFSET4 = [[-1, 0, 0, 0], [-2, 0, 0, 1], [-2, 0, 0, 1], [-2, 0, 0, 1]]
OFFSET8 = [[-2, 0, 0, 0, 0, 0, 0, 1], [-3, 0, 0, 0, 0, 0, 1, 2],
           [-4, 0, 0, 0, 0, 0, 1, 2], [-4, 0, 0, 0, 0, 0, 1, 2]]

# Synthesis window prototype numerators (D[t] * 8192), t = 0..10M-1.
D4_INT = [
    0, 18, 49, 90, 126, 128, 61, -100,
    -358, -670, -946, -1055, -848, -201, 944, 2544,
    4443, 6389, 8082, 9235, 9644, 9235, 8082, 6389,
    4443, 2544, 944, -201, -848, -1055, -946, -670,
    -358, -100, 61, 128, 126, 90, 49, 18,
]
D8_INT = [
    0, 10, 22, 36, 54, 75, 97, 117,
    132, 138, 131, 106, 59, -12, -108, -229,
    -371, -526, -685, -835, -960, -1042, -1063, -1004,
    -848, -580, -192, 322, 959, 1711, 2561, 3486,
    4456, 5438, 6395, 7287, 8078, 8734, 9224, 9528,
    9631, 9528, 9224, 8734, 8078, 7287, 6395, 5438,
    4456, 3486, 2561, 1711, 959, 322, -192, -580,
    -848, -1004, -1063, -1042, -960, -835, -685, -526,
    -371, -229, -108, -12, 59, 106, 131, 138,
    132, 117, 97, 75, 54, 36, 22, 10,
]

FREQ_HZ = [16000, 32000, 44100, 48000]
SYNCWORD = 0x9C


def _proto(nsub):
    ints = D8_INT if nsub == 8 else D4_INT
    return [v / 8192.0 for v in ints]


def synth_coeffs(nsub):
    """g[k][t] for t = 0..10M-1 (see module docstring)."""
    D = _proto(nsub)
    c = 1.5 * nsub
    return [[D[t] * math.cos(math.pi / nsub * (k + 0.5) * (t - c))
             for t in range(10 * nsub)] for k in range(nsub)]


def analysis_coeffs(nsub):
    """a[k][u] for u = 0..10M-1 (see module docstring)."""
    D = _proto(nsub)
    L = 10 * nsub
    c = 1.5 * nsub - 1.0
    return [[(D[L - 1 - u] / nsub) *
             math.cos(math.pi / nsub * (k + 0.5) * (u - c))
             for u in range(L)] for k in range(nsub)]


def crc8_bits(bits):
    crc = 0x0F
    for bit in bits:
        top = ((crc >> 7) ^ bit) & 1
        crc = (crc << 1) & 0xFF
        if top:
            crc ^= 0x1D
    return crc


def frame_len_of(b1, bitpool):
    blocks = 4 + ((b1 >> 4) & 3) * 4
    mode = (b1 >> 2) & 3
    nsub = 8 if (b1 & 1) else 4
    nch = 1 if mode == 0 else 2
    audio_bits = blocks * bitpool * (2 if mode == 1 else 1)
    joint_bits = nsub if mode == 3 else 0
    return 4 + (nch * nsub * 4) // 8 + (joint_bits + audio_bits + 7) // 8


# ---------------------------------------------------------------------------
# Bit allocation (A2DP App. B algorithm, shared encoder/decoder by design)
# ---------------------------------------------------------------------------

def calc_bits(mode, alloc, freq, nsub, bitpool, sf, nch):
    """Return bits[ch][sb].  alloc: 0=loudness, 1=SNR.  mode: 0=mono,
    1=dual, 2=stereo, 3=joint stereo."""
    bits = [[0] * nsub for _ in range(nch)]

    def bitneed(ch, sb):
        if alloc == 1:
            return sf[ch][sb]
        if sf[ch][sb] == 0:
            return -5
        off = (OFFSET4 if nsub == 4 else OFFSET8)[freq][sb]
        loud = sf[ch][sb] - off
        return loud // 2 if loud > 0 else loud

    def slice_loop(bn_list, pool):
        """bn_list: list of bitneed rows sharing one pool.  Returns
        (bits_rows, final_bitslice)."""
        max_bn = max(max(r) for r in bn_list)
        bitcount = 0
        slicecount = 0
        bitslice = max_bn + 1
        while True:
            bitslice -= 1
            bitcount += slicecount
            slicecount = 0
            for bn in bn_list:
                for v in bn:
                    if bitslice + 1 < v < bitslice + 16:
                        slicecount += 1
                    elif v == bitslice + 1:
                        slicecount += 2
            if not (bitcount + slicecount < pool):
                break
        if bitcount + slicecount == pool:
            bitcount += slicecount
            bitslice -= 1
        rows = []
        for bn in bn_list:
            rows.append([0 if v < bitslice + 2 else min(v - bitslice, 16)
                         for v in bn])
        return rows, bitcount, bitslice

    if mode in (0, 1):
        for ch in range(nch):
            bn = [[bitneed(ch, sb) for sb in range(nsub)]]
            rows, bitcount, bitslice = slice_loop(bn, bitpool)
            bits[ch] = rows[0]
            bn0 = bn[0]
            for sb in range(nsub):
                if bitcount >= bitpool:
                    break
                if 2 <= bits[ch][sb] < 16:
                    bits[ch][sb] += 1
                    bitcount += 1
                elif bn0[sb] == bitslice + 1 and bitpool > bitcount + 1:
                    bits[ch][sb] = 2
                    bitcount += 2
            for sb in range(nsub):
                if bitcount >= bitpool:
                    break
                if bits[ch][sb] < 16:
                    bits[ch][sb] += 1
                    bitcount += 1
    else:
        bn = [[bitneed(ch, sb) for sb in range(nsub)] for ch in range(2)]
        rows, bitcount, bitslice = slice_loop(bn, bitpool)
        bits = rows
        ch, sb = 0, 0
        while bitcount < bitpool:
            if 2 <= bits[ch][sb] < 16:
                bits[ch][sb] += 1
                bitcount += 1
            elif bn[ch][sb] == bitslice + 1 and bitpool > bitcount + 1:
                bits[ch][sb] = 2
                bitcount += 2
            if ch == 1:
                ch = 0
                sb += 1
                if sb >= nsub:
                    break
            else:
                ch = 1
        ch, sb = 0, 0
        while bitcount < bitpool:
            if bits[ch][sb] < 16:
                bits[ch][sb] += 1
                bitcount += 1
            if ch == 1:
                ch = 0
                sb += 1
                if sb >= nsub:
                    break
            else:
                ch = 1
    return bits


# ---------------------------------------------------------------------------
# Bitstream reader/writer (MSB-first)
# ---------------------------------------------------------------------------

class _Reader:
    def __init__(self, data):
        self.d = data
        self.pos = 0

    def bit_at(self, pos):
        return (self.d[pos >> 3] >> (7 - (pos & 7))) & 1

    def get(self, n):
        v = 0
        for _ in range(n):
            v = (v << 1) | self.bit_at(self.pos)
            self.pos += 1
        return v


# ---------------------------------------------------------------------------
# Decoder
# ---------------------------------------------------------------------------

class Decoder:
    def __init__(self):
        self.reset()

    def reset(self):
        self.hist = None   # hist[ch][lag][k], lag 0 = newest block
        self.cfg = None

    def _synth_block(self, sb_blk, ch, nsub, G):
        if self.hist[ch] is None:
            self.hist[ch] = [[0.0] * nsub for _ in range(10)]
        h = self.hist[ch]
        for j in range(9, 0, -1):
            h[j] = h[j - 1]
        h[0] = list(sb_blk)
        out = [0.0] * nsub
        for lag in range(10):
            row = h[lag]
            if not any(row):
                continue
            base = lag * nsub
            for k in range(nsub):
                sk = row[k]
                if sk == 0.0:
                    continue
                gk = G[k]
                for p in range(nsub):
                    out[p] += sk * gk[base + p]
        return out

    def decode_frame(self, data):
        """Decode one frame -> (interleaved s16 list, info dict)."""
        if len(data) < 4 or data[0] != SYNCWORD:
            raise ValueError("bad syncword")
        b1 = data[1]
        freq = (b1 >> 6) & 3
        blocks = 4 + ((b1 >> 4) & 3) * 4
        mode = (b1 >> 2) & 3
        alloc = (b1 >> 1) & 1
        nsub = 8 if (b1 & 1) else 4
        bitpool = data[2]
        nch = 1 if mode == 0 else 2
        r = _Reader(data)
        crc_bits = [r.bit_at(p) for p in range(8, 24)]
        pos = 32
        joint = 0
        if mode == 3:
            for sb in range(nsub):
                bit = r.bit_at(pos)
                pos += 1
                crc_bits.append(bit)
                if sb < nsub - 1:
                    joint |= bit << sb
        sf = [[0] * nsub for _ in range(nch)]
        for ch in range(nch):
            for sb in range(nsub):
                v = 0
                for _ in range(4):
                    bit = r.bit_at(pos)
                    pos += 1
                    crc_bits.append(bit)
                    v = (v << 1) | bit
                sf[ch][sb] = v
        if crc8_bits(crc_bits) != data[3]:
            raise ValueError("bad CRC")
        bits = calc_bits(mode, alloc, freq, nsub, bitpool, sf, nch)
        sb = [[[0.0] * nsub for _ in range(nch)] for _ in range(blocks)]
        for blk in range(blocks):
            for ch in range(nch):
                for s in range(nsub):
                    nb = bits[ch][s]
                    if nb == 0:
                        continue
                    code = 0
                    for _ in range(nb):
                        code = (code << 1) | r.bit_at(pos)
                        pos += 1
                    levels = (1 << nb) - 1
                    sb[blk][ch][s] = ((2 * code + 1) / levels - 1.0) * \
                        (2.0 ** (sf[ch][s] + 1))
        if mode == 3:
            for blk in range(blocks):
                for s in range(nsub - 1):
                    if joint & (1 << s):
                        t = sb[blk][0][s] + sb[blk][1][s]
                        sb[blk][1][s] = sb[blk][0][s] - sb[blk][1][s]
                        sb[blk][0][s] = t
        key = (freq, nsub, nch)
        if self.cfg != key:
            self.reset()
            self.cfg = key
            self.hist = [None, None]
        G = synth_coeffs(nsub)
        chans = [[] for _ in range(nch)]
        for blk in range(blocks):
            for ch in range(nch):
                chans[ch].extend(self._synth_block(sb[blk][ch], ch, nsub, G))
        pcm = []
        for i in range(blocks * nsub):
            for ch in range(nch):
                v = chans[ch][i]
                v = max(-32768.0, min(32767.0, v))
                pcm.append(int(round(v)))
        info = dict(freq=freq, blocks=blocks, mode=mode, alloc=alloc,
                    nsub=nsub, bitpool=bitpool, nch=nch, sf=sf, joint=joint)
        return pcm, info

    def decode_stream(self, data):
        pcm = []
        off = 0
        while off < len(data):
            fl = frame_len_of(data[off + 1], data[off + 2])
            p, _ = self.decode_frame(data[off:off + fl])
            pcm.extend(p)
            off += fl
        return pcm


# ---------------------------------------------------------------------------
# Encoder
# ---------------------------------------------------------------------------

def _sf_of(vals):
    mx = 0.0
    for v in vals:
        e = abs(v) if v >= 0 else abs(v) - 1.0
        if e > mx:
            mx = e
    return 0 if mx < 1 else min(15, int(math.floor(math.log2(mx))))


class Encoder:
    def __init__(self, freq=2, blocks=16, mode=2, alloc=0, nsub=8, bitpool=32):
        self.freq, self.blocks, self.mode = freq, blocks, mode
        self.alloc, self.nsub, self.bitpool = alloc, nsub, bitpool
        self.nch = 1 if mode == 0 else 2
        self.A = analysis_coeffs(nsub)
        self.hist = [[], []]

    def _analyze_block(self, ch, new_samples):
        h = self.hist[ch]
        h.extend(new_samples)
        M = self.nsub
        L = 10 * M
        win = ([0.0] * (L - len(h)) + h) if len(h) < L else h[-L:]
        out = []
        for k in range(M):
            row = self.A[k]
            s = 0.0
            for u in range(L):
                s += win[u] * row[u]
            out.append(s)
        if len(h) > L:
            del h[:len(h) - L]
        return out

    def encode_frame(self, pcm_interleaved):
        M, B, nch = self.nsub, self.blocks, self.nch
        sb = [[[0.0] * M for _ in range(nch)] for _ in range(B)]
        for ch in range(nch):
            chan = [pcm_interleaved[i * nch + ch] for i in range(B * M)]
            for blk in range(B):
                sb[blk][ch] = self._analyze_block(
                    ch, chan[blk * M:(blk + 1) * M])
        joint_mask = 0
        if self.mode == 3:
            for k in range(M - 1):
                lv = [sb[b][0][k] for b in range(B)]
                rv = [sb[b][1][k] for b in range(B)]
                mv = [(l + r) / 2 for l, r in zip(lv, rv)]
                sv = [(l - r) / 2 for l, r in zip(lv, rv)]
                if _sf_of(mv) + _sf_of(sv) < _sf_of(lv) + _sf_of(rv):
                    joint_mask |= 1 << k
                    for b in range(B):
                        sb[b][0][k] = mv[b]
                        sb[b][1][k] = sv[b]
        sf = [[_sf_of([sb[b][ch][k] for b in range(B)]) for k in range(M)]
              for ch in range(nch)]
        bits = calc_bits(self.mode, self.alloc, self.freq, M,
                         self.bitpool, sf, nch)
        b1 = (self.freq << 6) | (((B // 4) - 1) << 4) | (self.mode << 2) | \
            (self.alloc << 1) | (1 if M == 8 else 0)
        body = []

        def put(v, n):
            for i in range(n - 1, -1, -1):
                body.append((v >> i) & 1)

        if self.mode == 3:
            for k in range(M):
                put(1 if (joint_mask >> k) & 1 else 0, 1)
        for ch in range(nch):
            for k in range(M):
                put(sf[ch][k], 4)
        for blk in range(B):
            for ch in range(nch):
                for k in range(M):
                    nb = bits[ch][k]
                    if nb == 0:
                        continue
                    levels = (1 << nb) - 1
                    s = sb[blk][ch][k]
                    code = int(round(((s / (2.0 ** (sf[ch][k] + 1))) + 1.0)
                                     * levels / 2 - 0.5))
                    put(max(0, min(levels, code)), nb)
        crc_bits = []
        for byte in (b1, self.bitpool):
            for i in range(7, -1, -1):
                crc_bits.append((byte >> i) & 1)
        crc_bits += body[:(M if self.mode == 3 else 0) + 4 * M * nch]
        crc = crc8_bits(crc_bits)
        allbits = []
        for byte in (SYNCWORD, b1, self.bitpool, crc):
            for i in range(7, -1, -1):
                allbits.append((byte >> i) & 1)
        allbits += body
        while len(allbits) % 8:
            allbits.append(0)
        out = bytearray()
        for i in range(0, len(allbits), 8):
            v = 0
            for bit in allbits[i:i + 8]:
                v = (v << 1) | bit
            out.append(v)
        return bytes(out)

    def encode_stream(self, pcm):
        need = self.blocks * self.nsub * self.nch
        out = b""
        for i in range(0, len(pcm) // need * need, need):
            out += self.encode_frame(pcm[i:i + need])
        return out


# ---------------------------------------------------------------------------
# Test-vector generation
# ---------------------------------------------------------------------------

def _sine(n, amp, freq, fs, phase=0.0):
    return [int(round(amp * math.sin(2 * math.pi * freq * i / fs + phase)))
            for i in range(n)]


def _interleave(chans):
    out = []
    for i in range(len(chans[0])):
        for c in chans:
            out.append(c[i])
    return out


def build_cases():
    cases = []

    def add(name, enc_kwargs, chans_pcm, nframes):
        enc = Encoder(**enc_kwargs)
        nch = enc.nch
        per = enc.blocks * enc.nsub
        pcm = chans_pcm[:per * nch * nframes]
        data = enc.encode_stream(pcm)
        dec = Decoder()
        exp = dec.decode_stream(data)
        cases.append(dict(name=name, cfg=enc_kwargs, data=data, pcm=exp,
                          nch=nch, rate=FREQ_HZ[enc_kwargs.get('freq', 2)],
                          per_frame=per, nframes=nframes,
                          frame_len=len(data) // nframes))

    # silence: joint stereo 48k, 8 subbands, 16 blocks, loudness
    z = [0] * (128 * 2)
    add("silence_joint8",
        dict(freq=3, blocks=16, mode=3, alloc=0, nsub=8, bitpool=51),
        _interleave([z, z]), 2)

    # DC constant: mono 44.1k, 8 subbands, 16 blocks, SNR
    dc = [10000] * (128 * 4)
    add("dc_mono8",
        dict(freq=2, blocks=16, mode=0, alloc=1, nsub=8, bitpool=42),
        dc, 4)

    # sine stereo joint: 48k, 8 subbands, 16 blocks, loudness, L != R
    fs = 48000
    n = 128 * 3
    add("sine_joint8",
        dict(freq=3, blocks=16, mode=3, alloc=0, nsub=8, bitpool=51),
        _interleave([_sine(n, 12000, 440, fs), _sine(n, 6000, 440, fs)]), 3)

    # sine mono 4 subbands, SNR, 12 blocks
    fs = 44100
    add("sine_mono4_snr",
        dict(freq=2, blocks=12, mode=0, alloc=1, nsub=4, bitpool=24),
        _sine(48 * 3, 10000, 880, fs), 3)

    # dual channel: 32k, 8 subbands, 8 blocks, loudness, per-channel pools
    fs = 32000
    add("sine_dual8",
        dict(freq=1, blocks=8, mode=1, alloc=0, nsub=8, bitpool=32),
        _interleave([_sine(64 * 3, 9000, 330, fs),
                     _sine(64 * 3, 9000, 660, fs)]), 3)

    # stereo (non-joint) 16k, 4 subbands, 4 blocks, SNR
    fs = 16000
    add("sine_stereo4_snr",
        dict(freq=0, blocks=4, mode=2, alloc=1, nsub=4, bitpool=16),
        _interleave([_sine(16 * 3, 8000, 220, fs),
                     _sine(16 * 3, 8000, 220, fs, phase=math.pi / 2)]), 3)
    return cases


def _fmt_bytes(name, data):
    lines = [f"static const uint8_t {name}[] = {{"]
    for i in range(0, len(data), 16):
        lines.append("    " + ", ".join(f"0x{b:02X}" for b in data[i:i + 16])
                     + ",")
    lines.append("};")
    return "\n".join(lines)


def _fmt_s16(name, vals):
    lines = [f"static const int16_t {name}[] = {{"]
    for i in range(0, len(vals), 8):
        lines.append("    " + ", ".join(str(v) for v in vals[i:i + 8]) + ",")
    lines.append("};")
    return "\n".join(lines)


def generate_header():
    cases = build_cases()
    out = []
    out.append("/* Generated by tests/sbc_ref.py -- do not edit by hand.")
    out.append(" * Frame bytes from the Python reference SBC encoder; expected")
    out.append(" * PCM from the Python reference SBC decoder (same script).")
    out.append(" * Regenerate: python3 tests/sbc_ref.py */")
    out.append("#ifndef SBC_VECTORS_H")
    out.append("#define SBC_VECTORS_H")
    out.append("")
    for c in cases:
        nm = c['name']
        out.append(_fmt_bytes(f"sbc_vec_{nm}_frames", c['data']))
        out.append(_fmt_s16(f"sbc_vec_{nm}_pcm", c['pcm']))
        out.append(
            f"static const struct {{ int frame_len, nframes, channels; "
            f"int rate_hz, samples_per_frame_per_ch; }} "
            f"sbc_vec_{nm}_meta = {{{c['frame_len']}, {c['nframes']}, "
            f"{c['nch']}, {c['rate']}, {c['per_frame']}}};")
        out.append("")
    out.append("#endif /* SBC_VECTORS_H */")
    return "\n".join(out) + "\n", cases


def main():
    check = "--check" in sys.argv
    text, cases = generate_header()
    for c in cases:
        print(f"{c['name']}: {c['nframes']} frames x {c['frame_len']} B, "
              f"{c['nch']} ch @ {c['rate']} Hz, "
              f"{len(c['pcm'])} expected samples")
    if check:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "sbc_vectors.h")
        cur = open(path).read()
        if cur != text:
            print("sbc_vectors.h is stale; regenerate with: "
                  "python3 tests/sbc_ref.py", file=sys.stderr)
            return 1
        print("sbc_vectors.h up to date")
        return 0
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "sbc_vectors.h")
    open(path, "w").write(text)
    print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
