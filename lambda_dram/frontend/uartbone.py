#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Bridge core copied from LambdaEth (hardware-proven on the Tang Mega 138K Pro
# Dock UART) and extended with a bus timeout for DRAM bring-up.
# SPDX-License-Identifier: BSD-2-Clause

"""UART-to-Wishbone bridge.

Drives a 32-bit Wishbone initiator from a simple byte protocol on a UART,
allowing a host to access CSRs and memory windows.

Protocol (all multi-byte values big-endian, addresses in bytes):

* Write: ``'W' A3 A2 A1 A0 D3 D2 D1 D0``  ->  response ``'w'``
* Read:  ``'R' A3 A2 A1 A0``              ->  response ``'r' D3 D2 D1 D0``

Unknown command bytes are ignored, so the host can resynchronize by pausing
and retrying. Addresses are word-aligned (the two LSBs are dropped); writes
use full word selects.

If the target never acks (e.g. a DRAM access before initialization), the
transaction is aborted after ``timeout`` cycles: the response is still sent
(reads return 0xDEADDEAD) and ``bus_timeout`` pulses for one cycle so the SoC
can count timeouts in a debug register.

See ``scripts/bringup_tang_mega.py`` for the host side.
"""

from amaranth.hdl import Module, Signal, Cat, C
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from amaranth_soc import wishbone
from amaranth_soc.memory import MemoryMap

from .serial import AsyncSerialRX, AsyncSerialTX


__all__ = ["UARTWishboneBridge", "WishboneCSRWindow"]


CMD_WRITE  = ord("W")
CMD_READ   = ord("R")
RESP_WRITE = ord("w")
RESP_READ  = ord("r")


class UARTWishboneBridge(wiring.Component):
    """UART-driven Wishbone initiator.

    Parameters
    ----------
    addr_width : int
        Wishbone address width (word addresses).
    divisor : int
        UART clock divisor (``round(clk_freq / baudrate)``).
    timeout : int or None
        Abort a bus transaction after this many cycles without ack
        (None disables the watchdog).

    Ports
    -----
    rx_i : In(1), tx_o : Out(1)
        UART pins.
    wb : Out(wishbone.Signature)
        32-bit Wishbone initiator (granularity 8).
    bus_timeout : Out(1)
        One-cycle pulse when a transaction is aborted by the watchdog.
    """
    def __init__(self, *, addr_width, divisor, timeout=2**22):
        self.divisor = divisor
        self.timeout = timeout
        super().__init__({
            "rx_i":        In(1, init=1),
            "tx_o":        Out(1, init=1),
            "wb":          Out(wishbone.Signature(addr_width=addr_width, data_width=32,
                                                  granularity=8)),
            "bus_timeout": Out(1),
        })

    def elaborate(self, platform):
        m = Module()

        m.submodules.uart_rx = uart_rx = AsyncSerialRX(divisor=self.divisor)
        m.submodules.uart_tx = uart_tx = AsyncSerialTX(divisor=self.divisor)
        m.d.comb += [
            uart_rx.i.eq(self.rx_i),
            self.tx_o.eq(uart_tx.o),
            uart_rx.ack.eq(1),  # Always accept received bytes.
        ]

        wb = self.wb

        is_write = Signal()
        addr     = Signal(32)
        data     = Signal(32)
        count    = Signal(range(5))

        rx_stb  = Signal()
        rx_data = Signal(8)
        m.d.comb += [
            rx_stb.eq(uart_rx.rdy),
            rx_data.eq(uart_rx.data),
        ]

        m.d.comb += [
            wb.adr.eq(addr[2:]),
            wb.dat_w.eq(data),
            wb.sel.eq(2**len(wb.sel) - 1),
            wb.we.eq(is_write),
        ]

        if self.timeout is not None:
            watchdog = Signal(range(self.timeout + 1))

        with m.FSM():
            with m.State("CMD"):
                with m.If(rx_stb):
                    m.d.sync += count.eq(0)
                    with m.If(rx_data == CMD_WRITE):
                        m.d.sync += is_write.eq(1)
                        m.next = "ADDR"
                    with m.Elif(rx_data == CMD_READ):
                        m.d.sync += is_write.eq(0)
                        m.next = "ADDR"

            with m.State("ADDR"):
                with m.If(rx_stb):
                    m.d.sync += [
                        addr.eq(Cat(rx_data, addr[:24])),
                        count.eq(count + 1),
                    ]
                    with m.If(count == 3):
                        m.d.sync += count.eq(0)
                        if self.timeout is not None:
                            m.d.sync += watchdog.eq(0)
                        with m.If(is_write):
                            m.next = "DATA"
                        with m.Else():
                            m.next = "BUS"

            with m.State("DATA"):
                with m.If(rx_stb):
                    m.d.sync += [
                        data.eq(Cat(rx_data, data[:24])),
                        count.eq(count + 1),
                    ]
                    with m.If(count == 3):
                        m.d.sync += count.eq(0)
                        if self.timeout is not None:
                            m.d.sync += watchdog.eq(0)
                        m.next = "BUS"

            with m.State("BUS"):
                m.d.comb += [
                    wb.cyc.eq(1),
                    wb.stb.eq(1),
                ]
                with m.If(wb.ack):
                    m.d.sync += data.eq(wb.dat_r)
                    m.next = "RESP"
                if self.timeout is not None:
                    m.d.sync += watchdog.eq(watchdog + 1)
                    with m.If(watchdog == self.timeout):
                        m.d.comb += self.bus_timeout.eq(1)
                        m.d.sync += data.eq(0xDEADDEAD)
                        m.next = "RESP"

            with m.State("RESP"):
                with m.If(is_write):
                    m.d.comb += uart_tx.data.eq(RESP_WRITE)
                with m.Else():
                    m.d.comb += uart_tx.data.eq(RESP_READ)
                m.d.comb += uart_tx.ack.eq(uart_tx.rdy)
                with m.If(uart_tx.rdy):
                    m.d.sync += count.eq(0)
                    with m.If(is_write):
                        m.next = "CMD"
                    with m.Else():
                        m.next = "RDATA"

            with m.State("RDATA"):
                # Send read data, big-endian.
                byte = Signal(8)
                with m.Switch(count):
                    for i in range(4):
                        with m.Case(i):
                            m.d.comb += byte.eq(data[8*(3 - i):8*(4 - i)])
                m.d.comb += [
                    uart_tx.data.eq(byte),
                    uart_tx.ack.eq(uart_tx.rdy),
                ]
                with m.If(uart_tx.rdy):
                    m.d.sync += count.eq(count + 1)
                    with m.If(count == 3):
                        m.next = "CMD"

        return m


class WishboneCSRWindow(wiring.Component):
    """Byte-granularity Wishbone target driving a 32-bit CSR bus.

    Unlike :class:`amaranth_soc.csr.wishbone.WishboneCSRBridge` (whose Wishbone
    granularity equals the CSR data width), this adapter keeps granularity 8 so
    it can sit under a byte-addressed :class:`amaranth_soc.wishbone.Decoder`
    next to memory windows. One CSR word occupies 4 consecutive byte addresses.

    CSR conventions honored (see amaranth-soc): ``r_data`` is sampled one cycle
    after ``r_stb``; writes strobe ``w_stb`` for one cycle (full words only,
    byte selects are ignored).
    """
    def __init__(self, csr_bus, *, path=("csr",)):
        if csr_bus.data_width != 32:
            raise ValueError(f"CSR bus data width must be 32, not {csr_bus.data_width}")
        self._csr_bus = csr_bus
        aw = csr_bus.addr_width
        super().__init__({
            "wb": In(wishbone.Signature(addr_width=aw, data_width=32, granularity=8)),
        })
        memory_map = MemoryMap(addr_width=aw + 2, data_width=8)
        for info in csr_bus.memory_map.all_resources():
            name = []
            for elem in info.path:
                if isinstance(elem, tuple):
                    name += [str(x) for x in elem]
                else:
                    name.append(str(elem))
            memory_map.add_resource(info.resource, name=tuple(name),
                                    size=(info.end - info.start)*4, addr=info.start*4)
        self.wb.memory_map = memory_map

    def elaborate(self, platform):
        m = Module()
        wb, bus = self.wb, self._csr_bus

        m.d.comb += [
            bus.addr.eq(wb.adr),
            bus.w_data.eq(wb.dat_w),
        ]

        read_pending = Signal()
        with m.If(read_pending):
            # r_data is valid exactly one cycle after r_stb.
            m.d.sync += read_pending.eq(0)
            m.d.comb += [
                wb.ack.eq(1),
                wb.dat_r.eq(bus.r_data),
            ]
        with m.Elif(wb.cyc & wb.stb):
            with m.If(wb.we):
                m.d.comb += [
                    bus.w_stb.eq(1),
                    wb.ack.eq(1),
                ]
            with m.Else():
                m.d.comb += bus.r_stb.eq(1)
                m.d.sync += read_pending.eq(1)
        return m
