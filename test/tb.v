`timescale 1ns / 1ps

module tb;
    reg        clk;
    reg        rst_n;
    reg        ena;
    reg  [7:0] ui_in;
    reg  [7:0] uio_in;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

`ifdef GL_TEST
    wire VPWR = 1'b1;
    wire VGND = 1'b0;
`endif

    initial begin
        $dumpfile("tb.fst");
        $dumpvars(0, tb);
    end

`ifdef GL_TEST
    tt_um_costinemanuelv_gps_daily_trigger user_project (
        .VPWR   (VPWR),
        .VGND   (VGND),
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );
`else
    // Faster parameters keep RTL regression time short. Production defaults
    // remain 50 MHz, 9600 baud, and a 50 ms trigger pulse.
    tt_um_costinemanuelv_gps_daily_trigger #(
        .CLK_FREQ_HZ   (1_000_000),
        .UART_BAUD     (100_000),
        .PULSE_WIDTH_MS(1)
    ) user_project (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );
`endif
endmodule
