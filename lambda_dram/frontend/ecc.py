#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM / LiteX:
# Copyright (c) 2018-2021 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""ECC frontend: adds SECDED (Single Error Correction, Double Error Detection)
to a NativePort.

Features:
- Single Error Correction / Double Error Detection (Hamming + parity).
- Error injection (``flip``) and error reporting (``sec_errors``/``ded_errors``).

Limitations (same as LiteDRAM):
- Write byte-enable granularity is one ECC word: partial writes within an ECC
  word are not supported (flagged via ``we_error``).
"""

from functools import reduce
from operator import xor

from amaranth.hdl import *

from lambda_dram.common import NativePort

# SECDED helpers -------------------------------------------------------------------------------------

def compute_m_n(k):
    """Number of syndrome bits ``m`` and codeword bits ``n`` for ``k`` data bits."""
    m = 1
    while 2**m < (m + k + 1):
        m = m + 1
    n = m + k
    return m, n


def compute_syndrome_positions(m):
    """1-based positions of the syndrome bits in the codeword (powers of two)."""
    r = []
    i = 1
    while i <= m:
        r.append(i)
        i = i << 1
    return r


def compute_data_positions(m):
    """1-based positions of the data bits in the codeword."""
    e = compute_syndrome_positions(m)
    return [i for i in range(1, m + 1) if i not in e]


def compute_cover_positions(m, p):
    """1-based positions of the bits covered by the syndrome bit at position ``p``."""
    r = []
    i = p
    while i <= m:
        for j in range(min(p, m - i + 1)):
            r.append(i + j)
        i += 2*p
    return r

# ECCEncoder -----------------------------------------------------------------------------------------

class ECCEncoder(Elaboratable):
    """SECDED encoder: k data bits -> n+1 codeword bits (Hamming + parity)."""
    def __init__(self, k):
        self.k = k
        m, n = compute_m_n(k)
        self.m, self.n = m, n
        self.i = Signal(k)
        self.o = Signal(n + 1)

    def elaborate(self, platform):
        m_ = Module()
        k, m, n = self.k, self.m, self.n

        codeword_d   = Signal(n)
        codeword_d_p = Signal(n)
        syndrome     = Signal(m)
        parity       = Signal()

        # Place data bits in codeword.
        d_pos = compute_data_positions(n)
        for i, d in enumerate(d_pos):
            m_.d.comb += codeword_d[d-1].eq(self.i[i])

        # Compute syndrome bits over the data-only codeword.
        p_pos = compute_syndrome_positions(n)
        for i, p in enumerate(p_pos):
            covered = compute_cover_positions(n, 2**i)
            m_.d.comb += syndrome[i].eq(reduce(xor, [codeword_d[c-1] for c in covered]))

        # Merge data + syndrome bits.
        stmts = [codeword_d_p.eq(codeword_d)]
        m_.d.comb += stmts
        for i, p in enumerate(p_pos):
            m_.d.comb += codeword_d_p[p-1].eq(syndrome[i])

        # Overall parity + output.
        m_.d.comb += [
            parity.eq(reduce(xor, [codeword_d_p[i] for i in range(n)])),
            self.o.eq(Cat(parity, codeword_d_p)),
        ]
        return m_

# ECCDecoder -----------------------------------------------------------------------------------------

class ECCDecoder(Elaboratable):
    """SECDED decoder: n+1 codeword bits -> k data bits + sec/ded status."""
    def __init__(self, k):
        self.k = k
        m, n = compute_m_n(k)
        self.m, self.n = m, n
        self.enable = Signal()
        self.i = Signal(n + 1)
        self.o = Signal(k)
        self.sec = Signal()
        self.ded = Signal()

    def elaborate(self, platform):
        m_ = Module()
        k, m, n = self.k, self.m, self.n

        syndrome   = Signal(m)
        parity     = Signal()
        codeword   = Signal(n)
        codeword_c = Signal(n)

        # Overall parity of the received word; strip the parity bit.
        m_.d.comb += [
            parity.eq(reduce(xor, [self.i[i] for i in range(n + 1)])),
            codeword.eq(self.i[1:]),
        ]

        # Recompute the syndrome (0 when disabled: passthrough).
        p_pos = compute_syndrome_positions(n)
        syndrome_raw = Signal(m)
        for i, p in enumerate(p_pos):
            covered = compute_cover_positions(n, 2**i)
            m_.d.comb += syndrome_raw[i].eq(reduce(xor, [codeword[c-1] for c in covered]))
        m_.d.comb += syndrome.eq(Mux(self.enable, syndrome_raw, 0))

        # Locate/correct the error bit (if any).
        with m_.Switch(syndrome):
            for i in range(1, 2**m):
                with m_.Case(i):
                    m_.d.comb += codeword_c.eq(codeword ^ (1 << (i - 1)))
            with m_.Default():
                m_.d.comb += codeword_c.eq(codeword)

        # Extract data + status.
        d_pos = compute_data_positions(n)
        for i, d in enumerate(d_pos):
            m_.d.comb += self.o[i].eq(codeword_c[d-1])
        with m_.If(syndrome != 0):
            # Even parity with a nonzero syndrome: two errors (uncorrectable).
            with m_.If(~parity):
                m_.d.comb += self.ded.eq(1)
            with m_.Else():
                m_.d.comb += self.sec.eq(1)
        return m_

# NativePortECC --------------------------------------------------------------------------------------

class NativePortECC(Elaboratable):
    """SECDED wrapper between a user NativePort and a (wider) controller port.

    ``port_from`` carries user data of width ``k*burst_cycles``; ``port_to``
    must be wide enough for ``(n+1)*burst_cycles`` codeword bits.

    Control/status signals (wrap in CSRs at the SoC level as needed):
    - enable (init=1) : ECC decoding enable.
    - clear (pulse)   : clear the error counters.
    - sec_errors / ded_errors : corrected / detected-uncorrectable error counts.
    - flip : XORed into the first 8 codeword bits (error injection).
    - we_error : pulses when a partial (sub-ECC-word) write is attempted.
    """
    def __init__(self, port_from, port_to, burst_cycles=8, with_error_injection=False):
        _, n = compute_m_n(port_from.data_width//burst_cycles)
        assert port_to.data_width >= (n + 1)*burst_cycles

        self.port_from    = port_from
        self.port_to      = port_to
        self.burst_cycles = burst_cycles
        self.with_error_injection = with_error_injection

        self.enable       = Signal(init=1)
        self.clear        = Signal()
        self.sec_errors   = Signal(32)
        self.ded_errors   = Signal(32)
        self.sec_detected = Signal()
        self.ded_detected = Signal()
        self.we_error     = Signal()
        if with_error_injection:
            self.flip = Signal(8)

    def elaborate(self, platform):
        m = Module()
        port_from    = self.port_from
        port_to      = self.port_to
        burst_cycles = self.burst_cycles

        dw_from = port_from.data_width
        dw_to   = port_to.data_width
        k       = dw_from // burst_cycles
        _, n    = compute_m_n(k)
        ecc_to  = dw_to // burst_cycles

        # Cmd ----------------------------------------------------------------------------------
        m.d.comb += [
            port_to.cmd.valid.eq(port_from.cmd.valid),
            port_from.cmd.ready.eq(port_to.cmd.ready),
            port_to.cmd.payload.eq(port_from.cmd.payload),
            port_to.flush.eq(port_from.flush),
        ]

        # Wdata (ECC encoding, combinational + register stage) ---------------------------------
        enc_data = Signal(dw_to)
        enc_we   = Signal(dw_to//8)
        for i in range(burst_cycles):
            enc = ECCEncoder(k)
            m.submodules[f"encoder{i}"] = enc
            m.d.comb += enc.i.eq(port_from.wdata.p.data[i*k:(i+1)*k])
            m.d.comb += enc_data[i*ecc_to:(i+1)*ecc_to].eq(enc.o)
            # A full ECC word must always be stored: if any byte enable of the
            # user word is set, write the whole codeword.
            with m.If(port_from.wdata.p.we[i*k//8:(i+1)*k//8] != 0):
                m.d.comb += enc_we[i*ecc_to//8:(i+1)*ecc_to//8].eq(2**(ecc_to//8) - 1)
            # Byte-enable granularity error detection.
            with m.If(port_from.wdata.valid
                      & (port_from.wdata.p.we[i*k//8:(i+1)*k//8] != (2**(k//8) - 1))
                      & (port_from.wdata.p.we[i*k//8:(i+1)*k//8] != 0)):
                m.d.comb += self.we_error.eq(1)

        # Register stage (LiteDRAM bufferizes the encoder output).
        wdata_valid_r = Signal()
        wdata_data_r  = Signal(dw_to)
        wdata_we_r    = Signal(dw_to//8)
        with m.If(port_from.wdata.valid & port_from.wdata.ready):
            m.d.sync += [
                wdata_valid_r.eq(1),
                wdata_data_r.eq(enc_data),
                wdata_we_r.eq(enc_we),
            ]
        with m.Elif(port_to.wdata.ready):
            m.d.sync += wdata_valid_r.eq(0)
        m.d.comb += [
            port_from.wdata.ready.eq(~wdata_valid_r | port_to.wdata.ready),
            port_to.wdata.valid.eq(wdata_valid_r),
            port_to.wdata.p.data.eq(wdata_data_r),
            port_to.wdata.p.we.eq(wdata_we_r),
        ]
        if self.with_error_injection:
            m.d.comb += port_to.wdata.p.data[:8].eq(self.flip ^ wdata_data_r[:8])

        # Rdata (ECC decoding, combinational) ---------------------------------------------------
        sec = Signal(burst_cycles)
        ded = Signal(burst_cycles)
        m.d.comb += [
            port_from.rdata.valid.eq(port_to.rdata.valid),
            port_to.rdata.ready.eq(port_from.rdata.ready),
        ]
        for i in range(burst_cycles):
            dec = ECCDecoder(k)
            m.submodules[f"decoder{i}"] = dec
            m.d.comb += [
                dec.enable.eq(self.enable),
                dec.i.eq(port_to.rdata.p.data[i*ecc_to:(i+1)*ecc_to]),
                port_from.rdata.p.data[i*k:(i+1)*k].eq(dec.o),
            ]
            with m.If(port_from.rdata.valid):
                m.d.comb += [
                    sec[i].eq(dec.sec),
                    ded[i].eq(dec.ded),
                ]

        # Error counting -------------------------------------------------------------------------
        with m.If(self.clear):
            m.d.sync += [
                self.sec_errors.eq(0),
                self.ded_errors.eq(0),
                self.sec_detected.eq(0),
                self.ded_detected.eq(0),
            ]
        with m.Else():
            with m.If((self.sec_errors != 2**32 - 1) & (sec != 0)):
                m.d.sync += [
                    self.sec_detected.eq(1),
                    self.sec_errors.eq(self.sec_errors + 1),
                ]
            with m.If((self.ded_errors != 2**32 - 1) & (ded != 0)):
                m.d.sync += [
                    self.ded_detected.eq(1),
                    self.ded_errors.eq(self.ded_errors + 1),
                ]
        return m
