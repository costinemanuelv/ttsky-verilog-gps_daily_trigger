# SPDX-FileCopyrightText: 2026 Costin-Emanuel Vasile
# SPDX-License-Identifier: Apache-2.0

import os

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Timer

IS_GATE_LEVEL = os.getenv("GATES", "no").lower() == "yes"
CLOCK_PERIOD_NS = 20 if IS_GATE_LEVEL else 1_000
UART_BAUD = 9_600 if IS_GATE_LEVEL else 100_000
UART_BIT_NS = round(1_000_000_000 / UART_BAUD)


def set_ui_bit(dut, bit: int, value: int) -> None:
    current = int(dut.ui_in.value)
    if value:
        current |= 1 << bit
    else:
        current &= ~(1 << bit)
    dut.ui_in.value = current


def set_cfg_field(dut, field: int) -> None:
    current = int(dut.ui_in.value)
    current &= ~(0b11 << 4)
    current |= (field & 0b11) << 4
    dut.ui_in.value = current


async def reset_dut(dut) -> None:
    dut.ena.value = 1
    # UART idles high; all other dedicated inputs start low.
    dut.ui_in.value = 0x01
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 8)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 8)


async def write_config(dut, field: int, value: int) -> None:
    """Drive the bundled configuration bus around a synchronized WE pulse."""
    set_cfg_field(dut, field)
    dut.uio_in.value = value
    await ClockCycles(dut.clk, 2)
    set_ui_bit(dut, 3, 1)
    await ClockCycles(dut.clk, 5)
    set_ui_bit(dut, 3, 0)
    await ClockCycles(dut.clk, 3)


async def clear_errors(dut) -> None:
    set_ui_bit(dut, 2, 1)
    await ClockCycles(dut.clk, 5)
    set_ui_bit(dut, 2, 0)
    await ClockCycles(dut.clk, 3)


def nmea_sentence(body: str, corrupt_checksum: bool = False) -> bytes:
    checksum = 0
    for character in body.encode("ascii"):
        checksum ^= character
    if corrupt_checksum:
        checksum ^= 0x01
    return f"${body}*{checksum:02X}\r\n".encode("ascii")


async def uart_send_byte(dut, value: int) -> None:
    set_ui_bit(dut, 0, 0)
    await Timer(UART_BIT_NS, unit="ns")
    for bit in range(8):
        set_ui_bit(dut, 0, (value >> bit) & 1)
        await Timer(UART_BIT_NS, unit="ns")
    set_ui_bit(dut, 0, 1)
    await Timer(UART_BIT_NS, unit="ns")


async def uart_send(dut, payload: bytes) -> None:
    set_ui_bit(dut, 0, 1)
    await Timer(2 * UART_BIT_NS, unit="ns")
    for value in payload:
        await uart_send_byte(dut, value)
    await Timer(2 * UART_BIT_NS, unit="ns")


async def pulse_pps(dut, high_cycles: int = 8) -> None:
    set_ui_bit(dut, 1, 1)
    await ClockCycles(dut.clk, high_cycles)
    set_ui_bit(dut, 1, 0)
    await ClockCycles(dut.clk, 5)


@cocotb.test()
async def test_gps_daily_trigger(dut):
    cocotb.start_soon(Clock(dut.clk, CLOCK_PERIOD_NS, unit="ns").start())
    await reset_dut(dut)

    assert int(dut.uio_oe.value) == 0, "All uio pins must remain inputs"
    assert int(dut.uio_out.value) == 0, "Unused uio output path must be zero"
    assert int(dut.uo_out.value) == 0, "All status outputs must reset low"

    # Target UTC = 12:34:57. The parser associates RMC 12:34:56 with
    # the following PPS and adds one second.
    await write_config(dut, 0, 12)
    assert ((int(dut.uo_out.value) >> 7) & 1) == 0
    await write_config(dut, 1, 34)
    assert ((int(dut.uo_out.value) >> 7) & 1) == 0
    await write_config(dut, 2, 57)
    assert ((int(dut.uo_out.value) >> 7) & 1) == 1, "Target should be armed"

    # Gate-level regression is intentionally a small interface/configuration
    # smoke test. Full serial testing is performed on the RTL model.
    if IS_GATE_LEVEL:
        return

    valid_body = "GPRMC,123456.00,A,4807.038,N,01131.000,E,0.0,0.0,010100,,,A"
    await uart_send(dut, nmea_sentence(valid_body))
    await ClockCycles(dut.clk, 5)
    assert ((int(dut.uo_out.value) >> 1) & 1) == 1, "Valid RMC was not accepted"

    await pulse_pps(dut)

    outputs = int(dut.uo_out.value)
    assert ((outputs >> 6) & 1) == 1, "PPS was not associated with RMC time"
    assert (outputs & 1) == 1, "Trigger did not assert at the configured UTC"

    await Timer(1_200, unit="us")
    assert (int(dut.uo_out.value) & 1) == 0, "Trigger pulse did not finish"

    # A checksum failure must set GPS_SENTENCE_NOK and ERR_CLR must clear it.
    await uart_send(dut, nmea_sentence(valid_body, corrupt_checksum=True))
    await ClockCycles(dut.clk, 5)
    assert ((int(dut.uo_out.value) >> 2) & 1) == 1, "Bad checksum was not reported"
    await clear_errors(dut)
    assert ((int(dut.uo_out.value) >> 2) & 1) == 0, "ERR_CLR did not clear GPS error"

    # A checksum-valid RMC sentence with V status must set FIX_INVALID.
    invalid_fix_body = "GPRMC,123457.00,V,4807.038,N,01131.000,E,0.0,0.0,010100,,,N"
    await uart_send(dut, nmea_sentence(invalid_fix_body))
    await ClockCycles(dut.clk, 5)
    assert ((int(dut.uo_out.value) >> 3) & 1) == 1, "Invalid fix was not reported"
    await clear_errors(dut)
    assert ((int(dut.uo_out.value) >> 3) & 1) == 0

    # Invalid configuration data disarms the target and sets CONFIG_ERR.
    await write_config(dut, 0, 24)
    outputs = int(dut.uo_out.value)
    assert ((outputs >> 4) & 1) == 1, "Invalid hour was not reported"
    assert ((outputs >> 7) & 1) == 0, "Invalid configuration must disarm the target"
