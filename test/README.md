# GPS daily trigger testbench

The cocotb test exercises the Tiny Tapeout top module, including target configuration, UART reception of a checksum-valid `$GPRMC` sentence, PPS association, trigger generation, checksum error reporting, invalid-fix reporting, error clearing, and invalid configuration handling.

Run the RTL test with:

```sh
make -B
```

The RTL wrapper uses reduced simulation-only parameters: a 1 MHz clock, 100 kbaud UART, and a 1 ms trigger pulse. The synthesised top-module defaults remain 50 MHz, 9600 baud, and 50 ms.

After hardening, copy the generated gate-level netlist to `test/gate_level_netlist.v` and run:

```sh
make -B GATES=yes
```

The gate-level test is intentionally limited to reset, pin directions, and target configuration to keep simulation time reasonable.
