#!/usr/bin/env python3
#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Host-side DDR3 bring-up for the Tang Mega 138K Pro Dock over the UART bridge.

Talks the UARTWishboneBridge protocol on /dev/ttyUSB7 (115200 8N1):
'W' addr32be data32be -> 'w' ; 'R' addr32be -> 'r' data32be.

Bring-up sequence (`bringup` command, also available as individual steps):

1. ``id``      -- bridge sanity: id/status/debug registers.
2. ``init``    -- JEDEC DDR3 power-up through the DFII CSRs (software DFI
                  control, real delays).
3. ``level``   -- read leveling: per byte lane, scan rdly_dq (8 taps) x
                  bitslip (4), score with burstdet, center the window
                  (litedram BIOS sdram_leveling.c algorithm).
4. sel=1       -- hand the DFI over to the memory controller.
5. ``memtest`` -- pattern tests through the DRAM window.

Deliberately uses raw termios, not pyserial: the repo root serial.py (the
Amaranth UART) shadows the pyserial package.

Usage:
    python3 scripts/bringup_tang_mega.py [--port /dev/ttyUSB7] bringup
    python3 scripts/bringup_tang_mega.py id|dump|init|level|memtest|status
    python3 scripts/bringup_tang_mega.py read debug__status
    python3 scripts/bringup_tang_mega.py write dfii__control 1
"""

import argparse
import json
import os
import sys
import time
import random

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import termios


# Serial / bridge protocol ---------------------------------------------------------------------

def open_serial(path, baudrate=115200):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
    attrs = termios.tcgetattr(fd)
    baud = getattr(termios, f"B{baudrate}")
    attrs[0] = 0                      # iflag
    attrs[1] = 0                      # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag
    attrs[3] = 0                      # lflag
    attrs[4] = baud                   # ispeed
    attrs[5] = baud                   # ospeed
    attrs[6][termios.VMIN]  = 0
    attrs[6][termios.VTIME] = 5       # 0.5 s read timeout
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def drain(fd):
    """Discard stale bytes (e.g. left over from a previous bitstream)."""
    while os.read(fd, 4096):
        pass


def read_exact(fd, n, what="response"):
    data = b""
    while len(data) < n:
        chunk = os.read(fd, n - len(data))
        if not chunk:
            raise TimeoutError(f"timeout waiting for {what} "
                               f"(got {data.hex() or 'nothing'})")
        data += chunk
    return data


def wait_for(fd, marker, what, limit=64):
    """Scan for a response marker byte, skipping stale bytes."""
    skipped = b""
    for _ in range(limit):
        byte = read_exact(fd, 1, what)
        if byte == marker:
            return
        skipped += byte
    raise IOError(f"no {what} marker (skipped {skipped.hex()})")


class Bus:
    """Bridge access with resynchronization.

    A transient sync-domain reset (or a lost byte) can eat a transaction: the
    bridge FSM restarts and the remaining command bytes are misinterpreted.
    On timeout, flush the command pipe with 9 idle bytes (0x00 is ignored in
    the CMD state; at worst it completes a stale command as a write to the
    read-only id register), drain, and retry.
    """
    RETRIES = 3

    def __init__(self, fd, csr_map):
        self.fd = fd
        self.csr_map = csr_map
        self.resyncs = 0

    def _resync(self):
        self.resyncs += 1
        os.write(self.fd, b"\x00" * 9)
        time.sleep(0.05)
        drain(self.fd)

    def read(self, addr):
        for attempt in range(self.RETRIES):
            try:
                os.write(self.fd, b"R" + addr.to_bytes(4, "big"))
                wait_for(self.fd, b"r", f"read response @{addr:#x}")
                return int.from_bytes(read_exact(self.fd, 4, "read data"), "big")
            except (TimeoutError, IOError):
                if attempt == self.RETRIES - 1:
                    raise
                self._resync()

    def write(self, addr, value):
        for attempt in range(self.RETRIES):
            try:
                os.write(self.fd, b"W" + addr.to_bytes(4, "big")
                         + (value & 0xffffffff).to_bytes(4, "big"))
                wait_for(self.fd, b"w", f"write ack @{addr:#x}")
                return
            except (TimeoutError, IOError):
                if attempt == self.RETRIES - 1:
                    raise
                self._resync()

    def addr(self, name):
        return self.csr_map[name]["addr"]

    def read_reg(self, name):
        info = self.csr_map[name]
        value = 0
        for i in range(info["size"] // 4):
            value |= self.read(info["addr"] + 4*i) << (32*i)
        return value

    def write_reg(self, name, value):
        info = self.csr_map[name]
        for i in range(max(1, info["size"] // 4)):
            self.write(info["addr"] + 4*i, (value >> (32*i)) & 0xffffffff)


# DFII helpers -----------------------------------------------------------------------------------

from lambda_dram.init import (get_sdram_phy_init_sequence, DFII_CONTROL_SEL,
                              DFII_CONTROL_CKE, DFII_CONTROL_ODT, DFII_CONTROL_RESET_N,
                              DFII_COMMAND_CS, DFII_COMMAND_WE, DFII_COMMAND_CAS,
                              DFII_COMMAND_RAS, DFII_COMMAND_RDDATA)

DFII_CONTROL_HW = (DFII_CONTROL_SEL | DFII_CONTROL_CKE | DFII_CONTROL_ODT |
                   DFII_CONTROL_RESET_N)

from lambda_dram.init import DFII_COMMAND_WRDATA

CMD_ACT = DFII_COMMAND_RAS | DFII_COMMAND_CS
CMD_PRE = DFII_COMMAND_RAS | DFII_COMMAND_WE | DFII_COMMAND_CS
CMD_RD  = DFII_COMMAND_CAS | DFII_COMMAND_CS | DFII_COMMAND_RDDATA
CMD_WR  = DFII_COMMAND_CAS | DFII_COMMAND_WE | DFII_COMMAND_CS | DFII_COMMAND_WRDATA


def make_settings(rtt_nom, rtt_wr, ron):
    """PHY settings + module timings identical to the bitstream's."""
    from lambda_dram.modules import H5TQ4G63EFR
    from lambda_dram.phy.gw5ddrphy import GW5DDRPHY, GW5DDRPHYPads
    module = H5TQ4G63EFR(100e6, "1:2")
    pads   = GW5DDRPHYPads(databits=16, addressbits=module.geom_settings.addressbits,
                           bankbits=module.geom_settings.bankbits)
    phy    = GW5DDRPHY(pads, sys_clk_freq=100e6)
    # Electrical settings (litex target uses rtt_nom=disabled on this board).
    phy.settings.rtt    = rtt_nom
    phy.settings.rtt_wr = rtt_wr
    phy.settings.ron    = ron
    return phy.settings, module.timing_settings


def cmd_p0(bus, a, ba, value):
    """Issue a command on phase 0 (the PHY's rdphase: reads must go here)."""
    bus.write_reg("dfii__pi0__address", a)
    bus.write_reg("dfii__pi0__baddress", ba)
    bus.write_reg("dfii__pi0__command", value)
    bus.write_reg("dfii__pi0__command_issue", 1)


def cmd_p1(bus, a, ba, value):
    """Issue a command on phase 1 (the PHY's wrphase: writes must go here)."""
    bus.write_reg("dfii__pi1__address", a)
    bus.write_reg("dfii__pi1__baddress", ba)
    bus.write_reg("dfii__pi1__command", value)
    bus.write_reg("dfii__pi1__command_issue", 1)


def run_init(bus, phy_settings, timing_settings, verbose=True):
    """JEDEC DDR3 power-up through the DFII CSRs (software control)."""
    # Start from software control, everything low (CKE low, RESET_N low).
    bus.write_reg("dfii__control", 0)
    time.sleep(200e-6)  # tPW_RESET / reset low >= 200 us at power-up

    init_sequence, _ = get_sdram_phy_init_sequence(phy_settings, timing_settings)
    for step in init_sequence:
        if verbose:
            print(f"  {step.comment}")
        if step.kind == "control":
            bus.write_reg("dfii__control", step.value)
        else:
            cmd_p0(bus, step.address, step.bank, step.value)
        if step.delay_us:
            time.sleep(step.delay_us * 1e-6)
    time.sleep(1e-3)  # settle (DLL lock >= 512 ck)


def software_control(bus):
    bus.write_reg("dfii__control", DFII_CONTROL_CKE | DFII_CONTROL_ODT |
                  DFII_CONTROL_RESET_N)


def hardware_control(bus):
    bus.write_reg("dfii__control", DFII_CONTROL_HW)


# Read leveling ----------------------------------------------------------------------------------

NDELAYS   = 8
NBITSLIPS = 4
NMODULES  = 2
READS_PER_POINT = 2

# DFI test burst: 8 distinct 16-bit beats (4 per phase); each byte lane sees a
# distinct byte per beat so beat shifts and lane swaps are unambiguous.
LEVEL_BEATS = [0x1100, 0x3322, 0x5544, 0x7766, 0x9988, 0xbbaa, 0xddcc, 0xffee]
LEVEL_P0 = sum(b << (16*i) for i, b in enumerate(LEVEL_BEATS[:4]))
LEVEL_P1 = sum(b << (16*i) for i, b in enumerate(LEVEL_BEATS[4:]))


def set_rdly(bus, mask, rdly):
    bus.write_reg("phy__dly_sel", mask)
    bus.write_reg("phy__rdly_dq_rst", 1)
    for _ in range(rdly):
        bus.write_reg("phy__rdly_dq_inc", 1)
    bus.write_reg("phy__dly_sel", 0)  # dly_sel holds the DQS block: release!


def pulse_hold(bus, mask=None):
    """Resync the DQS capture FIFO pointers via a plain HOLD pulse.

    Reads issued at marginal rdly taps desync the DQS macro's read/write
    pointers *persistently* (all subsequent reads return stale FIFO entries,
    regardless of delay settings). Asserting HOLD (dly_sel) without touching
    any delay and releasing it resynchronizes the pointers -- but the release
    is racy (succeeds ~50% depending on the pointer phase), so callers must
    verify (see fifo_resync). Measured on GW5AST-138.
    """
    if mask is None:
        mask = (1 << NMODULES) - 1
    bus.write_reg("phy__dly_sel", mask)
    bus.write_reg("phy__dly_sel", 0)


def fifo_resync(bus, dram_base, max_tries=16):
    """HOLD-pulse until DRAM reads are provably fresh.

    Requires working delay settings. Uses two scratch native words with
    per-attempt distinct values so stale FIFO replays cannot pass. Returns
    the number of pulses needed.
    """
    a0 = dram_base + 0x40
    a1 = dram_base + 0x50
    pulses = 0
    for i in range(max_tries):
        v0 = 0x5a17c000 + i
        v1 = 0xc0de5a00 + i
        bus.write(a0, v0)
        bus.write(a1, v1)
        if (bus.read(a0) == v0 and bus.read(a1) == v1 and
                bus.read(a0) == v0):
            return pulses
        pulse_hold(bus)
        pulses += 1
    raise RuntimeError("DQS FIFO resync failed (reads stay stale after "
                       f"{max_tries} HOLD pulses)")


def set_bitslip(bus, mask, bitslip):
    bus.write_reg("phy__dly_sel", mask)
    bus.write_reg("phy__rdly_dq_bitslip_rst", 1)
    for _ in range(bitslip):
        bus.write_reg("phy__rdly_dq_bitslip", 1)
    bus.write_reg("phy__dly_sel", 0)


def sw_write_burst(bus):
    """Software BL8 write of the test pattern to bank 0, col 0 (row active)."""
    cmd_p1(bus, 0, 0, CMD_WR)


def sw_read_burst(bus):
    """Software BL8 read of bank 0, col 0; returns (rddata, burstdet_mask)."""
    bus.write_reg("phy__burstdet_clr", 1)
    cmd_p0(bus, 0, 0, CMD_RD)
    r0 = bus.read_reg("dfii__pi0__rddata")
    r1 = bus.read_reg("dfii__pi1__rddata")
    burstdet = bus.read_reg("phy__burstdet_seen")
    return (r0, r1), burstdet


def lane_bytes(r0, r1, module):
    """Extract the 8 bytes seen by one byte lane from a DFI read burst."""
    out = []
    for value in (r0, r1):
        for beat in range(4):
            out.append((value >> (16*beat + 8*module)) & 0xff)
    return out


LANE_EXPECTED = {m: [(b >> (8*m)) & 0xff for b in LEVEL_BEATS] for m in range(NMODULES)}

# Before the PHY's early_write_oe fix, the first two beats of every write
# burst were never driven (OSER4_MEM TX path lag): set to 2 to score leveling
# on beats 2..7 only when diagnosing write-path issues.
LANE_COMPARE_FROM = 0


def leveling_point_score(bus, module):
    """Write + read the pattern; score data correctness (0..READS_PER_POINT)."""
    score = 0
    for _ in range(READS_PER_POINT):
        sw_write_burst(bus)
        (r0, r1), burstdet = sw_read_burst(bus)
        got = lane_bytes(r0, r1, module)[LANE_COMPARE_FROM:]
        expected = LANE_EXPECTED[module][LANE_COMPARE_FROM:]
        if ((burstdet >> module) & 1) and got == expected:
            score += 1
    return score


def read_leveling_hw(bus, dram_base, verbose=True):
    """rdly x bitslip scan through the memory controller (DRAM window).

    Runs after control.sel=1: for every delay configuration a full native
    word is written and read back through the Wishbone DRAM window, and each
    byte lane (module) is scored on its own bytes. This calibrates the real
    controller datapath end-to-end (on this board the software-DFII read path
    and the controller path settle 2 beats apart, so leveling through the
    DFII CSRs alone picks a bitslip that fails hardware reads).
    Returns {module: (bitslip, rdly, window) or None}.
    """
    base = dram_base + 0x100

    def point_score():
        # Retry loop: the previous point's reads may have desynced the DQS
        # capture FIFO, and the HOLD-pulse resync is racy. A genuinely good
        # delay point scores full within a few attempts; bad points fail all.
        best = [0]*NMODULES
        for attempt in range(4):
            pulse_hold(bus)
            words = [0x00112233 + attempt, 0x44556677 + attempt,
                     0x8899aabb + attempt, 0xccddeeff ^ attempt]
            for k, v in enumerate(words):
                bus.write(base + 4*k, v)
            scores = [0]*NMODULES
            for _ in range(READS_PER_POINT):
                got = [bus.read(base + 4*k) for k in range(4)]
                for m in range(NMODULES):
                    mask = 0x00ff00ff << (8*m)
                    if all((g & mask) == (v & mask) for g, v in zip(got, words)):
                        scores[m] += 1
            best = [max(a, b) for a, b in zip(best, scores)]
            if all(s == READS_PER_POINT for s in best):
                break
        return best

    all_mask = (1 << NMODULES) - 1
    results = {m: {} for m in range(NMODULES)}
    for bitslip in range(NBITSLIPS):
        set_bitslip(bus, all_mask, bitslip)
        scores = {m: [] for m in range(NMODULES)}
        for rdly in range(NDELAYS):
            set_rdly(bus, all_mask, rdly)
            point = point_score()
            for m in range(NMODULES):
                scores[m].append(point[m])
        for m in range(NMODULES):
            results[m][bitslip] = scores[m]

    if verbose:
        for module in range(NMODULES):
            print(f"  module {module}:")
            for bitslip in range(NBITSLIPS):
                s = results[module][bitslip]
                marks = "".join("#" if x == READS_PER_POINT else
                                "x" if x else "." for x in s)
                print(f"    bitslip {bitslip}: {marks}  (rdly 0..7)")

    best = {}
    for module in range(NMODULES):
        best_cfg, best_run = None, 0
        for bitslip, scores in results[module].items():
            run_start, run_len = 0, 0
            cur_start, cur_len = 0, 0
            for i, s in enumerate(scores):
                if s == READS_PER_POINT:
                    if cur_len == 0:
                        cur_start = i
                    cur_len += 1
                    if cur_len > run_len:
                        run_start, run_len = cur_start, cur_len
                else:
                    cur_len = 0
            if run_len > best_run:
                best_run = run_len
                best_cfg = (bitslip, run_start + run_len//2)
        best[module] = None if best_cfg is None else (*best_cfg, best_run)

    for module, cfg in best.items():
        if cfg is None:
            continue
        bitslip, rdly, _ = cfg
        set_bitslip(bus, 1 << module, bitslip)
        set_rdly(bus, 1 << module, rdly)
    if all(cfg is not None for cfg in best.values()):
        # Verified resync: the scan's final reads were at marginal settings.
        pulses = fifo_resync(bus, dram_base)
        if verbose and pulses:
            print(f"  (FIFO resync took {pulses} HOLD pulses)")
    return best


def read_leveling(bus, verbose=True):
    """rdly x bitslip scan scored on written-pattern readback + burstdet.

    Software-DFII variant (diagnostic; the authoritative calibration is
    read_leveling_hw). Both modules share the scan (delays applied to both
    lanes at once, scored independently); the best per-module configuration
    is applied at the end.
    Returns {module: (bitslip, rdly, window) or None}.
    Reference: litedram BIOS sdram_leveling.c (write/read pattern scoring).
    """
    software_control(bus)
    # Activate row 0 of bank 0 and load the DFI write pattern.
    cmd_p0(bus, 0, 0, CMD_ACT)
    time.sleep(1e-3)
    bus.write_reg("dfii__pi0__wrdata", LEVEL_P0)
    bus.write_reg("dfii__pi1__wrdata", LEVEL_P1)

    all_mask = (1 << NMODULES) - 1
    results = {m: {} for m in range(NMODULES)}
    for bitslip in range(NBITSLIPS):
        set_bitslip(bus, all_mask, bitslip)
        scores = {m: [] for m in range(NMODULES)}
        for rdly in range(NDELAYS):
            set_rdly(bus, all_mask, rdly)
            for module in range(NMODULES):
                scores[module].append(leveling_point_score(bus, module))
        for module in range(NMODULES):
            results[module][bitslip] = scores[module]

    if verbose:
        for module in range(NMODULES):
            print(f"  module {module}:")
            for bitslip in range(NBITSLIPS):
                s = results[module][bitslip]
                marks = "".join("#" if x == READS_PER_POINT else
                                "x" if x else "." for x in s)
                print(f"    bitslip {bitslip}: {marks}  (rdly 0..7)")

    best = {}
    for module in range(NMODULES):
        best_cfg, best_run = None, 0
        for bitslip, scores in results[module].items():
            run_start, run_len = 0, 0
            cur_start, cur_len = 0, 0
            for i, s in enumerate(scores):
                if s == READS_PER_POINT:
                    if cur_len == 0:
                        cur_start = i
                    cur_len += 1
                    if cur_len > run_len:
                        run_start, run_len = cur_start, cur_len
                else:
                    cur_len = 0
            if run_len > best_run:
                best_run = run_len
                best_cfg = (bitslip, run_start + run_len//2)
        best[module] = None if best_cfg is None else (*best_cfg, best_run)

    # Precharge all and apply the best settings per module.
    cmd_p0(bus, 0x0400, 0, CMD_PRE)
    for module, cfg in best.items():
        if cfg is None:
            continue
        bitslip, rdly, _ = cfg
        set_bitslip(bus, 1 << module, bitslip)
        set_rdly(bus, 1 << module, rdly)
    return best


def leveling_debug(bus):
    """Dump raw readback per (bitslip, rdly) for diagnosis."""
    software_control(bus)
    cmd_p0(bus, 0, 0, CMD_ACT)
    time.sleep(1e-3)
    bus.write_reg("dfii__pi0__wrdata", LEVEL_P0)
    bus.write_reg("dfii__pi1__wrdata", LEVEL_P1)
    print(f"  expected: p0={LEVEL_P0:#018x} p1={LEVEL_P1:#018x}")
    all_mask = (1 << NMODULES) - 1
    for bitslip in range(NBITSLIPS):
        set_bitslip(bus, all_mask, bitslip)
        for rdly in range(NDELAYS):
            set_rdly(bus, all_mask, rdly)
            sw_write_burst(bus)
            (r0, r1), burstdet = sw_read_burst(bus)
            print(f"  bitslip={bitslip} rdly={rdly}: p0={r0:#018x} "
                  f"p1={r1:#018x} burstdet={burstdet:#04b}")
    cmd_p0(bus, 0x0400, 0, CMD_PRE)


# Memory test ------------------------------------------------------------------------------------

def memtest(bus, dram_base, size=4096, verbose=True):
    """Pattern tests through the DRAM window. Returns a list of error strings."""
    errors = []

    def check(name, pairs):
        bad = 0
        for addr, expected in pairs:
            got = bus.read(addr)
            if got != expected:
                bad += 1
                if bad <= 5:
                    errors.append(f"{name}: @{addr:#010x} expected {expected:#010x} "
                                  f"got {got:#010x}")
        if bad > 5:
            errors.append(f"{name}: ... {bad} mismatches total")
        if verbose:
            print(f"  {name}: {'OK' if bad == 0 else f'{bad} ERRORS'}")

    # 1. Single words, scattered addresses (different rows/banks).
    scatter = [(dram_base + off, val) for off, val in [
        (0x0000_0000, 0x00000000), (0x0000_0004, 0xffffffff),
        (0x0000_0008, 0x12345678), (0x0000_1000, 0xdeadbeef),
        (0x0010_0000, 0xa55a5aa5), (0x0100_0000, 0x0f0f0f0f),
        (0x0800_0000, 0xcafe1234), (0x1000_0000, 0x87654321),
    ]]
    for addr, val in scatter:
        bus.write(addr, val)
    check("scattered words", scatter)

    # 2. Walking ones / zeros.
    walk = []
    for i in range(32):
        walk.append((dram_base + 0x2000 + 4*i, 1 << i))
        walk.append((dram_base + 0x2100 + 4*i, ~(1 << i) & 0xffffffff))
    for addr, val in walk:
        bus.write(addr, val)
    check("walking 1s/0s", walk)

    # 3. Address-as-data burst.
    aad = [(dram_base + 0x4000 + 4*i, (dram_base + 0x4000 + 4*i) & 0xffffffff)
           for i in range(size//4)]
    for addr, val in aad:
        bus.write(addr, val)
    check(f"address-as-data ({size} bytes)", aad)

    # 4. PRBS (seeded random).
    rng = random.Random(0x1234)
    prbs = [(dram_base + 0x8000 + 4*i, rng.getrandbits(32)) for i in range(size//4)]
    for addr, val in prbs:
        bus.write(addr, val)
    check(f"prbs ({size} bytes)", prbs)

    return errors


# Status / reporting -------------------------------------------------------------------------------

def print_status(bus):
    status = bus.read_reg("debug__status")
    print(f"  id            = {bus.read_reg('debug__id'):#010x}")
    print(f"  pll_locked    = {status & 1}")
    print(f"  ddrdll_lock   = {(status >> 1) & 1}")
    print(f"  init_stop     = {(status >> 2) & 1}")
    print(f"  init_reset    = {(status >> 3) & 1}")
    print(f"  datavalid     = {(status >> 4) & 0b11:#04b}")
    print(f"  refresh_count = {bus.read_reg('debug__refresh_count')}")
    print(f"  cycles        = {bus.read_reg('debug__cycles'):#010x}")
    print(f"  bus_timeouts  = {bus.read_reg('debug__bus_timeouts')}")
    print(f"  dfi_cmds      = {bus.read_reg('debug__dfi_cmds')}")
    print(f"  burstdet_seen = {bus.read_reg('phy__burstdet_seen'):#04b}")


def check_id(bus, soc_id=0x4C445233):
    got = bus.read_reg("debug__id")
    if got != soc_id:
        raise SystemExit(f"FAIL: id register = {got:#010x}, expected {soc_id:#010x} "
                         f"(wrong bitstream or bridge broken)")
    # Scratch write/read.
    bus.write_reg("debug__scratch", 0xa5c3170e)
    assert bus.read_reg("debug__scratch") == 0xa5c3170e, "scratch readback failed"
    c0 = bus.read_reg("debug__cycles")
    c1 = bus.read_reg("debug__cycles")
    assert c1 != c0, "cycle counter is not running"
    print(f"  id OK ({got:#010x}), scratch OK, cycles running")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="/dev/ttyUSB7")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--csr-map", default="build/tang_mega_138k_pro_soc/csr.json")
    parser.add_argument("--rtt-nom", default="disabled",
                        choices=["disabled", "60ohm", "120ohm", "40ohm"],
                        help="MR1 Rtt_nom (litex uses disabled on this board)")
    parser.add_argument("--rtt-wr", default="60ohm",
                        choices=["disabled", "60ohm", "120ohm"])
    parser.add_argument("--ron", default="34ohm", choices=["40ohm", "34ohm"])
    parser.add_argument("--memtest-size", type=int, default=4096,
                        help="bytes per pattern region (UART-limited: ~1 kB/s)")
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("id")
    sub.add_parser("status")
    sub.add_parser("dump")
    sub.add_parser("init")
    sub.add_parser("level")
    sub.add_parser("level-sw")
    sub.add_parser("level-debug")
    sub.add_parser("memtest")
    sub.add_parser("bringup")
    p = sub.add_parser("read");  p.add_argument("target")
    p = sub.add_parser("write"); p.add_argument("target"); p.add_argument("value")
    args = parser.parse_args()

    with open(args.csr_map) as f:
        csr_map = json.load(f)
    dram_base = csr_map["dram"]["addr"]

    fd = open_serial(args.port, args.baudrate)
    bus = Bus(fd, csr_map)
    try:
        drain(fd)

        if args.cmd == "id":
            check_id(bus)

        elif args.cmd == "status":
            print_status(bus)

        elif args.cmd == "dump":
            for name, info in csr_map.items():
                if name == "dram":
                    continue
                value = bus.read_reg(name)
                print(f"{info['addr']:#010x} {name:32s} = "
                      f"{value:#0{2 + 2*info['size']}x}")

        elif args.cmd == "read":
            if args.target in csr_map:
                print(f"{args.target} = {bus.read_reg(args.target):#x}")
            else:
                addr = int(args.target, 0)
                print(f"{addr:#010x} = {bus.read(addr):#010x}")

        elif args.cmd == "write":
            value = int(args.value, 0)
            if args.target in csr_map:
                bus.write_reg(args.target, value)
            else:
                bus.write(int(args.target, 0), value)
            print("ok")

        elif args.cmd == "init":
            phy_settings, timing_settings = make_settings(args.rtt_nom, args.rtt_wr,
                                                          args.ron)
            run_init(bus, phy_settings, timing_settings)
            print("init done (software control)")

        elif args.cmd == "level-debug":
            leveling_debug(bus)

        elif args.cmd == "level-sw":
            best = read_leveling(bus)
            for module, cfg in best.items():
                if cfg is None:
                    print(f"  module {module}: NO working window!")
                else:
                    print(f"  module {module}: bitslip={cfg[0]} rdly={cfg[1]} "
                          f"(window {cfg[2]}/8)")

        elif args.cmd == "level":
            hardware_control(bus)
            best = read_leveling_hw(bus, dram_base)
            for module, cfg in best.items():
                if cfg is None:
                    print(f"  module {module}: NO working window!")
                else:
                    print(f"  module {module}: bitslip={cfg[0]} rdly={cfg[1]} "
                          f"(window {cfg[2]}/8)")

        elif args.cmd == "memtest":
            hardware_control(bus)
            errors = memtest(bus, dram_base, size=args.memtest_size)
            for err in errors:
                print("  " + err)
            print("memtest:", "PASS" if not errors else f"FAIL ({len(errors)} errors)")

        elif args.cmd == "bringup":
            print("[1/5] bridge sanity")
            check_id(bus)
            print_status(bus)

            print("[2/5] DDR3 init sequence (software control)")
            phy_settings, timing_settings = make_settings(args.rtt_nom, args.rtt_wr,
                                                          args.ron)
            run_init(bus, phy_settings, timing_settings)

            print("[3/5] handover to memory controller (control.sel=1)")
            hardware_control(bus)
            time.sleep(10e-3)
            r0 = bus.read_reg("debug__refresh_count")
            time.sleep(100e-3)
            r1 = bus.read_reg("debug__refresh_count")
            print(f"  refreshes in 100 ms: {r1 - r0} (expect ~12800 at tREFI 7.8us)")

            print("[4/5] read leveling (through the controller)")
            best = read_leveling_hw(bus, dram_base)
            ok = True
            for module, cfg in best.items():
                if cfg is None:
                    print(f"  module {module}: NO working window!")
                    ok = False
                else:
                    print(f"  module {module}: bitslip={cfg[0]} rdly={cfg[1]} "
                          f"(window {cfg[2]}/8)")
            if not ok:
                print_status(bus)
                raise SystemExit("FAIL: read leveling found no window; check "
                                 "burstdet/datavalid/status above, and CL/CWL "
                                 "vs MR0/MR2 (must be 6/5 at 100 MHz)")

            print("[5/5] memory test")
            errors = memtest(bus, dram_base, size=args.memtest_size)
            for err in errors:
                print("  " + err)
            if errors:
                print_status(bus)
                raise SystemExit(f"FAIL: memtest ({len(errors)} errors)")
            print()
            print("=== DDR3 BRING-UP PASS ===")
            for module, cfg in best.items():
                print(f"  lane {module}: bitslip={cfg[0]} rdly={cfg[1]} "
                      f"window={cfg[2]}/8")
            if bus.resyncs:
                print(f"  (note: {bus.resyncs} UART resyncs during the run)")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
