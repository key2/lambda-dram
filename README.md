# lambda-dram

An [Amaranth HDL](https://github.com/amaranth-lang/amaranth) port of
[LiteDRAM](https://github.com/enjoy-digital/litedram): a small, configurable DRAM controller.
It uses [amaranth-soc](https://github.com/amaranth-lang/amaranth-soc) for the CSR and Wishbone
buses.

## Architecture

The structure follows LiteDRAM closely:

```
                     NativePort (cmd/wdata/rdata streams)
User (Wishbone) ──► frontend.Wishbone2Native ──► core.Crossbar
                                                     │  per-bank requests + shared datapath
                                                     ▼
                                                 core.DRAMController
                                                  ├─ core.BankMachine ×N  (row tracking, ACT/PRE,
                                                  │                        tRC/tRAS/tWTP, auto-precharge)
                                                  ├─ core.Refresher       (tREFI timer, PRE-all + REF,
                                                  │                        postponing, ZQCS)
                                                  └─ core.Multiplexer     (command arbitration, steering
                                                     │                     to DFI phases, tRRD/tFAW/tCCD/tWTR,
                                                     │                     read/write turnaround, anti-starvation)
                                                     ▼
                                              dfii.DFIInjector (CSR software control for init)
                                                     ▼
                                                DFI (dfi.Interface, nphases)
                                                     ▼
                                    PHY (phy.SDRAMPHYModel in simulation, hardware PHYs TBD)
```

| lambda-dram                  | LiteDRAM equivalent            |
|------------------------------|--------------------------------|
| `lambda_dram.common`         | `litedram.common`              |
| `lambda_dram.modules`        | `litedram.modules` (DDR3 subset) |
| `lambda_dram.dfi`            | `litedram.phy.dfi`             |
| `lambda_dram.dfii`           | `litedram.dfii`                |
| `lambda_dram.init`           | `litedram.init` (SDR/DDR3)     |
| `lambda_dram.core.*`         | `litedram.core.*`              |
| `lambda_dram.frontend.wishbone` | `litedram.frontend.wishbone` |
| `lambda_dram.phy.model`      | `litedram.phy.model`           |

Interfaces are idiomatic Amaranth: native ports use `amaranth.lib.stream` with
`data.StructLayout` payloads, the DFI is a `wiring` signature, CSRs use `amaranth_soc.csr`
registers/bridge, and the user bus is `amaranth_soc.wishbone`.

## Usage

Simulation (DFI-level DRAM model):

```python
from lambda_dram.modules import MT41K128M16
from lambda_dram.phy.model import SDRAMPHYModel
from lambda_dram.core import DRAMCore

clk_freq = 100e6
module = MT41K128M16(clk_freq, "1:4")            # DDR3, 4 DFI phases
phy    = SDRAMPHYModel(module, data_width=16, clk_freq=clk_freq)
core   = DRAMCore(phy, module, clk_freq, with_dfii=True)
port   = core.crossbar.get_port()                 # native port (128-bit here)
```

Generate a standalone Verilog core (Wishbone user port + CSR init bus + DFI to your PHY):

```sh
python3 examples/gen_standalone_core.py --module H5TQ4G63EFR --sys-clk-freq 100e6 -o core.v
```

Run the tests:

```sh
python3 -m pytest tests/ -q
```

## Status

Ported and covered by simulation tests:

- Controller core: bank machines, refresher (with postponing + ZQCS), multiplexer,
  crossbar, timing controllers (tXXD, tFAW).
- Timings enforced/checked in tests: tRP, tRCD, tRAS, tRC, tRFC, tRRD, tFAW, tREFI.
- Native port read/write across banks/rows, byte-masked writes, read/write turnaround,
  data retention across refreshes.
- DFI injector with amaranth-soc CSRs + DDR3 init sequence (MR0-MR3, ZQCL) executed
  over the CSR bus in simulation.
- Frontends:
  - Wishbone (equal or narrower-than-port data width; 8/16/32/64-bit).
  - AXI4 (`frontend/axi.py`, amaranth-soc AXI4 interface: bursts, IDs, W/R arbitration).
  - Data-width up/down converters and clock-domain crossing, integrated in
    `Crossbar.get_port(data_width=..., clock_domain=...)`.
  - DMA reader/writer and BIST generator/checker (counter/PRBS31 patterns).
- **Pin-level validation against the Micron `ddr3.v` behavioral model** (cocotb +
  Icarus): `phy/sim_ddr3.py` is a pin-level 1:4 DDR3 sim PHY (command serialization,
  DQS preamble/postamble, tDQSS-aligned writes, CL-timed reads). The full stack
  (controller + DFII init + PHY) passes the model's protocol/timing checks with
  zero errors: real DDR3 power-up/MRS/ZQCL init, write/read bursts, masked writes,
  refresh retention. Run it with `python3 sim/run_micron.py` (or via
  `tests/test_micron.py`).
- **Gowin GW5A DDR3 PHY** (`phy/gw5ddrphy.py`, 1:2, DDR3-800): full port of
  litedram's `gw5ddrphy` with DDRDLL init sequencer, DQS/OSER4_MEM/IDES4_MEM
  datapaths, read-leveling CSRs (dly_sel/rdly/bitslip/burstdet). Elaboration +
  Verilog generation tested; hardware bring-up on the Tang Mega 138K Pro Dock
  is the next step (needs the Gowin toolchain and board CRG).
- Module database: DDR3 subset (Micron MT41K/J 64M16..512M16, Hynix H5TQ4G63CFR/EFR
  used on the Sipeed Tang Mega 138K Pro Dock) + a couple of SDR modules.

Not done yet (roadmap):

- Hardware bring-up of the GW5A PHY on the Tang Mega 138K Pro Dock (CRG with
  sys/sys2x/init clocks, pin constraints, BIOS-style init + leveling routine
  driving the DFII/PHY CSRs).
- litedram's remaining frontends: FIFO, ECC, bandwidth monitor.
- DDR2/DDR4/LPDDR4 command sets, multi-rank steering (structure is in place).

### Micron-model simulation notes

- The vendored `ddr3-sdram-verilog-model/` is pristine; `sim/run_micron.py`
  patches a *copy* in the build directory at build time (merges 5 legacy
  `input i; reg [n:0] i;` task ports that Icarus rejects).
- `sim/gen_sim_core.py` post-processes the Yosys-emitted Verilog: every
  `always @*` process gets an `initial` copy, because event-driven 4-state
  simulators do not evaluate `always @*` at time zero (constant or
  rarely-toggling inputs would otherwise stay X).

## Layout

```
lambda_dram/            the package
  common.py             settings, native port, timing controllers
  stream_utils.py       stream FIFOs / CDC / stride converters
  modules.py            DRAM module geometry/timings database
  dfi.py                DFI interface (wiring signatures)
  dfii.py               DFI injector (CSR software control)
  init.py               init sequences (structured, host-agnostic)
  core/                 controller: bankmachine, multiplexer, refresher, crossbar
  frontend/
    wishbone.py         Wishbone -> native port bridge
    axi.py              AXI4 -> native port bridge (bursts, IDs)
    adapter.py          width converters + clock-domain crossing
    dma.py              DMA reader/writer
    bist.py             BIST generator/checker (counter/PRBS31)
  phy/
    model.py            DFI-level DRAM model for simulation
    sim_ddr3.py         pin-level DDR3 sim PHY (1:4) for Micron-model validation
    gw5ddrphy.py        Gowin GW5A DDR3 PHY (1:2), Tang Mega 138K Pro Dock
examples/               standalone core generator
sim/                    cocotb + Icarus testbench against the Micron DDR3 model
tests/                  pytest + amaranth simulator tests
```

## Dependencies

- `amaranth >= 0.5` and [`amaranth-soc` (fork with AXI4 support)](https://github.com/key2/amaranth-soc)
  — installed automatically via `pip install -e .` (or `pip install -e ./amaranth-soc`
  when cloned as a sibling directory).
- For the Micron-model system test: `iverilog`, `cocotb >= 2.0`, and the
  [Micron DDR3 SDRAM Verilog model](https://www.micron.com/products/dram/ddr3-sdram)
  extracted into `ddr3-sdram-verilog-model/` (proprietary, not redistributed here;
  the test is skipped when absent).
- The LiteDRAM reference sources (`litedram/`, `litex/`, ...) are optional sibling
  clones, useful only for comparing against the original implementation.

## License

BSD-2-Clause, same as LiteDRAM (portions Copyright the LiteDRAM authors).
