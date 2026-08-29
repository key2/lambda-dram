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
  - Wishbone (equal or narrower-than-port data width; 8/16/32/64-bit; CTI burst
    merging with wide-word read cache).
  - AXI4 (`frontend/axi.py`, amaranth-soc AXI4 interface: bursts, IDs, W/R arbitration).
  - Data-width up/down converters and clock-domain crossing, integrated in
    `Crossbar.get_port(data_width=..., clock_domain=...)`.
  - DMA reader/writer and BIST generator/checker (counter/PRBS31 patterns).
  - DRAM FIFO (`frontend/fifo.py`): use the DRAM as a large FIFO, with automatic
    stream width conversion.
  - ECC (`frontend/ecc.py`): SECDED (Hamming + parity) NativePort wrapper with
    error injection and SEC/DED error counters.
  - Bandwidth monitor (`core/bandwidth.py`): CSR-based read/write command counting
    over configurable periods.
- Memory types: SDR, DDR2, DDR3, DDR4 (incl. 2x/4x fine refresh modes) and the
  LPDDR4 command set (BL16, dynamic Signal rd/wr phases in the multiplexer, MRW
  init sequence; needs an LPDDR4 PHY for hardware).
- Multi-rank: rank decode in the steerer, per-rank bank machines, all-rank
  refresh; dual-rank write/read validated against the (rank-aware) DFI model.
- **Pin-level validation against the Micron behavioral models** (cocotb + Icarus):
  - DDR3 (`phy/sim_ddr3.py`, 1:4): full power-up/MRS/ZQCL init + traffic against
    `ddr3.v` (1Gb x16, DDR3-800 CL6) with zero protocol/timing errors.
  - DDR2 (`phy/sim_ddr2.py`, 1:2): full EMR/MR/OCD init + traffic against
    `ddr2.v` (512Mb x16, DDR2-400 CL3) with zero protocol/timing errors.
  Both PHYs serialize commands/DQS/DQ with quarter-DRAM-cycle phase control
  (tDQSS-aligned writes, CL-timed reads). Run with
  `python3 sim/run_micron.py [--memtype ddr3|ddr2]` (or via `tests/test_micron.py`).
  DDR4 model validation requires a commercial simulator (Micron only ships
  encrypted DDR4 models); DDR4 is validated at the DFI level.
- **Gowin GW5A DDR3 PHY** (`phy/gw5ddrphy.py`, 1:2, DDR3-800): full port of
  litedram's `gw5ddrphy` with DDRDLL init sequencer, DQS/OSER4_MEM/IDES4_MEM
  datapaths, read-leveling CSRs (dly_sel/rdly/bitslip/burstdet). Elaboration +
  Verilog generation tested; hardware bring-up on the Tang Mega 138K Pro Dock
  is the next step (needs the Gowin toolchain and board CRG).
- Module database: DDR2 (MT47H32M16/64M16, P3R1GE4JGF), DDR3 (Micron MT41K/J
  64M16..512M16, Hynix H5TQ4G63CFR/EFR used on the Sipeed Tang Mega 138K Pro
  Dock), DDR4 (MT40A512M16), LPDDR4 (MT53E256M16D1) + a couple of SDR modules.

Not done yet (roadmap):

- Hardware bring-up of the GW5A PHY on the Tang Mega 138K Pro Dock (CRG with
  sys/sys2x/init clocks, pin constraints, BIOS-style init + leveling routine
  driving the DFII/PHY CSRs).
- LPDDR4 hardware PHY (controller-side command set is in place, incl. dynamic
  rd/wr phases); DRAM-FIFO automatic bypass mode; DDR4 pin-level sim PHY (needs
  a commercial simulator for the encrypted Micron models).

### Micron-model simulation notes

- The vendored Micron models are pristine; `sim/run_micron.py` patches a *copy*
  in the build directory at build time (merges 5 legacy
  `input i; reg [n:0] i;` task ports that Icarus rejects, in both models).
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
    wishbone.py         Wishbone -> native port bridge (CTI burst merging)
    axi.py              AXI4 -> native port bridge (bursts, IDs)
    adapter.py          width converters + clock-domain crossing
    dma.py              DMA reader/writer
    bist.py             BIST generator/checker (counter/PRBS31)
    fifo.py             DRAM-backed FIFO
    ecc.py              SECDED ECC port wrapper
  core/bandwidth.py     bandwidth monitor (CSR)
  phy/
    model.py            DFI-level DRAM model for simulation (multi-rank aware)
    sim_ddr3.py         pin-level DDR3 sim PHY (1:4) for Micron-model validation
    sim_ddr2.py         pin-level DDR2 sim PHY (1:2) for Micron-model validation
    gw5ddrphy.py        Gowin GW5A DDR3 PHY (1:2), Tang Mega 138K Pro Dock
examples/               standalone core generator
sim/                    cocotb + Icarus testbench against the Micron DDR3 model
tests/                  pytest + amaranth simulator tests
```

## Dependencies

- `amaranth >= 0.5` and [`amaranth-soc` (fork with AXI4 support)](https://github.com/key2/amaranth-soc)
  — installed automatically via `pip install -e .` (or `pip install -e ./amaranth-soc`
  when cloned as a sibling directory).
- For the Micron-model system tests: `iverilog`, `cocotb >= 2.0`, and the
  Micron DRAM Verilog models (proprietary, not redistributed here; the tests
  are skipped when absent):
  - DDR3 model extracted into `ddr3-sdram-verilog-model/`,
  - DDR2 model (512Mb) extracted into `3944512mb-ddr2/`.
- The LiteDRAM reference sources (`litedram/`, `litex/`, ...) are optional sibling
  clones, useful only for comparing against the original implementation.

## License

BSD-2-Clause, same as LiteDRAM (portions Copyright the LiteDRAM authors).
