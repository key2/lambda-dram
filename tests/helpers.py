#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Test helpers: tiny DDR3 module, native port drivers, DFI command sniffer."""

from amaranth.hdl import *

from lambda_dram.modules import DDR3Module, _TechnologyTimings, _SpeedgradeTimings
from lambda_dram.phy.model import SDRAMPHYModel
from lambda_dram.core import DRAMCore


class TinyDDR3(DDR3Module):
    """Small-geometry DDR3 module to keep simulation memories small."""
    nbanks = 4
    nrows  = 2048
    ncols  = 32
    technology_timings = _TechnologyTimings(
        tREFI=64e6/8192, tWTR=(4, 7.5), tCCD=(4, None), tRRD=(6, 10), tZQCS=(64, 80))
    speedgrade_timings = {
        "default": _SpeedgradeTimings(
            tRP=13.75, tRCD=13.75, tWR=13.75, tRFC=(64, None), tFAW=(None, 40), tRAS=35),
    }


def make_core(clk_freq=100e6, data_width=16, module_cls=TinyDDR3, nports=1,
              **controller_kwargs):
    """Build PHY model + core; returns (top_module, core, phy, port(s), module)."""
    module = module_cls(clk_freq, "1:4")
    phy    = SDRAMPHYModel(module, data_width=data_width, clk_freq=clk_freq)
    core   = DRAMCore(phy, module, clk_freq, **controller_kwargs)
    ports  = [core.crossbar.get_port() for _ in range(nports)]

    m = Module()
    m.submodules.phy  = phy
    m.submodules.core = core
    if nports == 1:
        return m, core, phy, ports[0], module
    return m, core, phy, ports, module

# CSR bus helpers -----------------------------------------------------------------------------------

def csr_addr(bus, path):
    """Resolve a register path ("cluster__reg") to its word address in the memory map."""
    def flatten(p):
        parts = []
        for elem in p:
            if isinstance(elem, tuple):
                parts += [str(x) for x in elem]
            else:
                parts.append(str(elem))
        return "__".join(parts)

    for info in bus.memory_map.all_resources():
        if flatten(info.path) == path:
            return info.start
    names = [flatten(info.path) for info in bus.memory_map.all_resources()]
    raise KeyError(f"{path} not found in {names}")


async def csr_write(ctx, bus, addr, value, width=32):
    """Write a value over the CSR bus (addresses are in data-bus-width word units)."""
    for i in range((width + 31)//32):
        ctx.set(bus.addr, addr + i)
        ctx.set(bus.w_stb, 1)
        ctx.set(bus.w_data, (value >> (32*i)) & 0xFFFFFFFF)
        await ctx.tick()
    ctx.set(bus.w_stb, 0)
    await ctx.tick()


async def csr_read(ctx, bus, addr, width=32):
    value = 0
    for i in range((width + 31)//32):
        ctx.set(bus.addr, addr + i)
        ctx.set(bus.r_stb, 1)
        await ctx.tick()
        ctx.set(bus.r_stb, 0)
        # r_data is valid in the cycle following the r_stb assertion.
        value |= ctx.get(bus.r_data) << (32*i)
        await ctx.tick()
    return value


async def run_init_sequence(ctx, bus, init_sequence, us_cycles=4):
    """Execute an init sequence against the DFIInjector CSR bus (phase 0).

    ``us_cycles``: number of clock cycles to wait per microsecond of delay
    (scaled down for simulation; real hosts must honor real time).
    """
    control_addr = csr_addr(bus, "control")
    command_addr = csr_addr(bus, "pi0__command")
    issue_addr   = csr_addr(bus, "pi0__command_issue")
    address_addr = csr_addr(bus, "pi0__address")
    badd_addr    = csr_addr(bus, "pi0__baddress")

    for step in init_sequence:
        if step.kind == "control":
            await csr_write(ctx, bus, control_addr, step.value)
        else:
            await csr_write(ctx, bus, address_addr, step.address)
            await csr_write(ctx, bus, badd_addr, step.bank)
            await csr_write(ctx, bus, command_addr, step.value)
            await csr_write(ctx, bus, issue_addr, 1)
        for _ in range(int(step.delay_us*us_cycles)):
            await ctx.tick()

# Native port drivers -------------------------------------------------------------------------------

async def nport_write(ctx, port, addr, data, we=None, last=True, domain="sync"):
    """Issue a write command and provide write data; returns after data is accepted."""
    if we is None:
        we = 2**len(port.wdata.p.we) - 1
    ctx.set(port.cmd.p.addr, addr)
    ctx.set(port.cmd.p.we, 1)
    ctx.set(port.cmd.p.last, 1 if last else 0)
    ctx.set(port.cmd.valid, 1)
    await ctx.tick(domain).until(port.cmd.ready)
    ctx.set(port.cmd.valid, 0)
    ctx.set(port.wdata.valid, 1)
    ctx.set(port.wdata.p.data, data)
    ctx.set(port.wdata.p.we, we)
    await ctx.tick(domain).until(port.wdata.ready)
    ctx.set(port.wdata.valid, 0)


async def nport_read(ctx, port, addr, last=True, domain="sync"):
    """Issue a read command and return read data."""
    ctx.set(port.cmd.p.addr, addr)
    ctx.set(port.cmd.p.we, 0)
    ctx.set(port.cmd.p.last, 1 if last else 0)
    ctx.set(port.cmd.valid, 1)
    await ctx.tick(domain).until(port.cmd.ready)
    ctx.set(port.cmd.valid, 0)
    ctx.set(port.rdata.ready, 1)
    data, = await ctx.tick(domain).sample(port.rdata.p.data).until(port.rdata.valid)
    return data

# DFI sniffer ---------------------------------------------------------------------------------------

class DFICommand:
    def __init__(self, cycle, phase, name, bank, address):
        self.cycle   = cycle
        self.phase   = phase
        self.name    = name
        self.bank    = bank
        self.address = address

    def __repr__(self):
        return f"@{self.cycle}.p{self.phase} {self.name} b{self.bank} a=0x{self.address:x}"


def decode_cmd(cs_n, ras_n, cas_n, we_n):
    if cs_n & 1:
        return None
    key = (ras_n, cas_n, we_n)
    return {
        (0, 1, 1): "ACT",
        (0, 1, 0): "PRE",
        (0, 0, 1): "REF",
        (0, 0, 0): "MRS",
        (1, 0, 1): "RD",
        (1, 0, 0): "WR",
        (1, 1, 0): "ZQC",
        (1, 1, 1): None,  # NOP (deselect)
    }[key]


def make_dfi_sniffer(dfi_iface, log, stop):
    """Returns an async process that decodes DFI commands into ``log`` each cycle."""
    async def sniffer(ctx):
        phases = dfi_iface.phases
        sigs = []
        for p in phases:
            sigs += [p.cs_n, p.ras_n, p.cas_n, p.we_n, p.bank, p.address]
        cycle = 0
        while not stop["stop"]:
            values = await ctx.tick().sample(*sigs)
            values = values[2:]  # drop clk/rst
            for np in range(len(phases)):
                cs_n, ras_n, cas_n, we_n, bank, address = values[6*np:6*(np+1)]
                name = decode_cmd(cs_n, ras_n, cas_n, we_n)
                if name is not None:
                    log.append(DFICommand(cycle, np, name, bank, address))
            cycle += 1
    return sniffer


def check_dfi_timings(log, timings, nphases, all_banks_addr_bit=10):
    """Check basic DRAM timing rules on a DFI command log (sys-cycle granularity).

    Returns a list of violation strings (empty when ok).
    """
    violations = []
    last = {}   # (bank, cmd) -> cycle
    last_any = {}  # cmd -> cycle (bank-agnostic, for REF/PRE-all)
    act_history = []  # cycles of ACTs (for tRRD/tFAW)

    rules = [
        # (prev, curr, timing name, same bank only)
        ("PRE", "ACT", "tRP",  True),
        ("PRE", "REF", "tRP",  False),
        ("ACT", "WR",  "tRCD", True),
        ("ACT", "RD",  "tRCD", True),
        ("ACT", "PRE", "tRAS", True),
        ("REF", "PRE", "tRFC", False),
        ("REF", "ACT", "tRFC", False),
        ("ACT", "ACT", "tRC",  True),
    ]

    def banks_of(cmd):
        if cmd.name in ("REF",):
            return ["all"]
        if cmd.name == "PRE" and (cmd.address >> all_banks_addr_bit) & 1:
            return ["all"]
        return [cmd.bank]

    for cmd in log:
        for prev_name, curr_name, tname, same_bank in rules:
            if cmd.name != curr_name:
                continue
            t = timings.get(tname)
            if t is None:
                continue
            for b in banks_of(cmd):
                keys = [(b, prev_name)]
                if b == "all":
                    keys = [(k, prev_name) for k in set(x[0] for x in last)]
                elif prev_name == "REF":
                    keys = [("all", prev_name)]
                for key in keys:
                    if key in last:
                        delta = cmd.cycle - last[key]
                        if delta < t:
                            violations.append(
                                f"{tname} violation: {prev_name}->{curr_name} bank={b} "
                                f"delta={delta} < {t} at {cmd}")
        # tRRD (any two ACTs) / tFAW (4 ACTs window)
        if cmd.name == "ACT":
            if act_history:
                trrd = timings.get("tRRD")
                if trrd is not None and cmd.cycle - act_history[-1] < trrd \
                        and cmd.cycle != act_history[-1]:
                    violations.append(
                        f"tRRD violation: delta={cmd.cycle - act_history[-1]} < {trrd} at {cmd}")
            tfaw = timings.get("tFAW")
            if tfaw is not None and len(act_history) >= 4:
                if cmd.cycle - act_history[-4] < tfaw:
                    violations.append(
                        f"tFAW violation: delta={cmd.cycle - act_history[-4]} < {tfaw} at {cmd}")
            act_history.append(cmd.cycle)

        for b in banks_of(cmd):
            last[(b, cmd.name)] = cmd.cycle
            if b == "all":
                # An all-banks command applies to every bank.
                for k in set(x[0] for x in last):
                    last[(k, cmd.name)] = cmd.cycle
    return violations
