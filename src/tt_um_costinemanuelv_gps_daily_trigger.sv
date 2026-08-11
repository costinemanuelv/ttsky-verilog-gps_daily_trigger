// SPDX-FileCopyrightText: 2026 Costin-Emanuel Vasile
// SPDX-License-Identifier: Apache-2.0

// Tiny Tapeout wrapper for the GPS-synchronized daily trigger.
//
// ui_in[0]    GPS UART RX
// ui_in[1]    GPS PPS
// ui_in[2]    clear sticky errors
// ui_in[3]    configuration write strobe
// ui_in[5:4]  configuration field: 0=hour, 1=minute, 2=second
// uio_in      configuration data
module tt_um_costinemanuelv_gps_daily_trigger #(
    parameter integer CLK_FREQ_HZ    = 50_000_000,
    parameter integer UART_BAUD      = 9_600,
    parameter integer PULSE_WIDTH_MS = 50
) (
    input  logic [7:0] ui_in,
    output logic [7:0] uo_out,
    input  logic [7:0] uio_in,
    output logic [7:0] uio_out,
    output logic [7:0] uio_oe,
    input  logic       ena,
    input  logic       clk,
    input  logic       rst_n
);
    logic trigger;
    logic gps_good;
    logic gps_bad;
    logic fix_invalid;
    logic config_error;
    logic pps_level;
    logic time_locked;
    logic armed;

    // Synchronize the two control strobes. cfg_field and cfg_data form a
    // bundled-data interface and must be held stable around CONFIG_WE.
    logic cfg_wr_meta_q;
    logic cfg_wr_sync_q;
    logic cfg_wr_sync_d_q;
    logic clear_meta_q;
    logic clear_sync_q;
    logic clear_sync_d_q;

    logic cfg_wr_pulse;
    logic clear_errors_pulse;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_wr_meta_q   <= 1'b0;
            cfg_wr_sync_q   <= 1'b0;
            cfg_wr_sync_d_q <= 1'b0;
            clear_meta_q    <= 1'b0;
            clear_sync_q    <= 1'b0;
            clear_sync_d_q  <= 1'b0;
        end else begin
            cfg_wr_meta_q   <= ui_in[3];
            cfg_wr_sync_q   <= cfg_wr_meta_q;
            cfg_wr_sync_d_q <= cfg_wr_sync_q;

            clear_meta_q    <= ui_in[2];
            clear_sync_q    <= clear_meta_q;
            clear_sync_d_q  <= clear_sync_q;
        end
    end

    assign cfg_wr_pulse      = cfg_wr_sync_q & ~cfg_wr_sync_d_q;
    assign clear_errors_pulse = clear_sync_q & ~clear_sync_d_q;

    gps_daily_trigger_core #(
        .CLK_FREQ_HZ        (CLK_FREQ_HZ),
        .UART_BAUD          (UART_BAUD),
        .PULSE_WIDTH_MS     (PULSE_WIDTH_MS),
        .ACCEPT_GN          (0),
        .CHECK_CHECKSUM     (1),
        .REQUIRE_FIX_VALID  (1),
        .ASSOCIATION_ADD_ONE(1)
    ) u_core (
        .clk_i             (clk),
        .rst_ni            (rst_n),
        .gps_uart_rx_i     (ui_in[0]),
        .gps_pps_i         (ui_in[1]),
        .cfg_wr_i          (cfg_wr_pulse),
        .cfg_field_i       (ui_in[5:4]),
        .cfg_data_i        (uio_in),
        .clear_errors_i    (clear_errors_pulse),
        .trigger_o         (trigger),
        .gps_data_good_o   (gps_good),
        .gps_data_bad_o    (gps_bad),
        .gps_fix_invalid_o (fix_invalid),
        .config_error_o    (config_error),
        .pps_tick_o        (pps_level),
        .time_locked_o     (time_locked),
        .armed_o           (armed)
    );

    always_comb begin
        uo_out[0] = trigger;
        uo_out[1] = gps_good;
        uo_out[2] = gps_bad;
        uo_out[3] = fix_invalid;
        uo_out[4] = config_error;
        uo_out[5] = pps_level;
        uo_out[6] = time_locked;
        uo_out[7] = armed;
    end

    // All bidirectional pins are used as configuration inputs.
    assign uio_out = 8'h00;
    assign uio_oe  = 8'h00;

    // Keep unused inputs visible to lint without affecting functionality.
    logic unused;
    always_comb begin
        unused = &{ena, ui_in[7:6], 1'b0};
    end
endmodule
