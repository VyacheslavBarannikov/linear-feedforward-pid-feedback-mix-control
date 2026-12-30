`timescale 1ns / 1ps

// Linear feedforward plus positional PI fine-trim controller (integer arithmetic).
module lin_ff_fb_pi #(
    parameter integer MULT_LATENCY = 4,
    parameter integer FF_SHIFT     = 0,
    parameter integer PI_SHIFT     = 0,
    parameter signed [47:0] I_ACC_MAX = 48'sd16383
)(
    input  wire               i_sys_clk,
    input  wire               i_rst_n,
    input  wire               i_update,        // start one control cycle
    input  wire               i_clear,         // clear integral accumulator
    input  wire               i_hold,          // freeze integral accumulator
    input  wire        [21:0] i_meas_input,    // measured input of feedforward path
    input  wire        [21:0] i_reference,     // setpoint of controlled variable
    input  wire        [21:0] i_meas_output,   // measured controlled variable
    input  wire        [23:0] i_ff_gain,       // feedforward gain
    input  wire        [15:0] i_ff_offset,     // feedforward offset
    input  wire        [15:0] i_Kp,            // proportional tuning coefficient
    input  wire        [15:0] i_Ki,            // integral tuning coefficient
    input  wire        [23:0] i_scale_factor,  // scheduling factor for Kp and Ki
    input  wire        [13:0] i_ctrl_min,      // control lower bound
    input  wire        [13:0] i_ctrl_max,      // control upper bound
    output reg                o_done,
    output reg                o_sat_high,
    output reg                o_sat_low,
    output reg         [13:0] o_control,
    output reg         [13:0] o_ff_base,
    output reg  signed [32:0] o_pid_correction
);

localparam [3:0] FSM_IDLE        = 4'd0;
localparam [3:0] FSM_FF_CAL      = 4'd1;
localparam [3:0] FSM_FF_CLAMP    = 4'd2;
localparam [3:0] FSM_SCALE_CAL   = 4'd3;
localparam [3:0] FSM_PID_P_LATCH = 4'd4;
localparam [3:0] FSM_PID_P_CAL   = 4'd5;
localparam [3:0] FSM_PID_I_LATCH = 4'd6;
localparam [3:0] FSM_PID_I_CAL   = 4'd7;
localparam [3:0] FSM_PID_OUT     = 4'd8;

localparam [3:0] MULT_WAIT = MULT_LATENCY - 4'd1;
localparam signed [47:0] PID_MAX =  48'sd2147483647;
localparam signed [47:0] PID_MIN = -48'sd2147483648;
localparam signed [47:0] I_ACC_MIN = -I_ACC_MAX;

reg [3:0]  rv_state;
reg [3:0]  rv_delay;
reg [23:0] rv_ff_a;
reg [21:0] rv_ff_b;
reg [15:0] rv_ff_off;
reg [26:0] rv_ff_sum;
reg [13:0] rv_ctrl_min, rv_ctrl_max;
reg [15:0] rv_kp_raw, rv_ki_raw;
reg [23:0] rv_scale;
reg [15:0] rv_kp_a, rv_ki_a;
reg [23:0] rv_kp_corr, rv_ki_corr;
reg signed [22:0] rv_error;
reg signed [24:0] rv_pid_a;
reg signed [22:0] rv_pid_b;
reg signed [47:0] rv_p_term, rv_i_step;
reg signed [47:0] rv_i_acc;
reg signed [32:0] rv_pid_result;
reg rv_clear, rv_hold;

wire [45:0] wv_ff_prod  = rv_ff_a * rv_ff_b;
wire [39:0] wv_kp_prod  = rv_kp_a * rv_scale;
wire [39:0] wv_ki_prod  = rv_ki_a * rv_scale;
wire [23:0] wv_kp_sat   = (|wv_kp_prod[39:24]) ? 24'hFFFFFF : wv_kp_prod[23:0];
wire [23:0] wv_ki_sat   = (|wv_ki_prod[39:24]) ? 24'hFFFFFF : wv_ki_prod[23:0];
wire signed [47:0] wv_pid_prod = rv_pid_a * rv_pid_b;

wire [26:0] wv_ff_sum   = (wv_ff_prod >> FF_SHIFT) + {11'd0, rv_ff_off};
wire [26:0] wv_ff_min   = {13'd0, rv_ctrl_min};
wire [26:0] wv_ff_max   = {13'd0, rv_ctrl_max};
wire [13:0] wv_ff_clamp = (wv_ff_sum < wv_ff_min) ? rv_ctrl_min :
                          (wv_ff_sum > wv_ff_max) ? rv_ctrl_max :
                          wv_ff_sum[13:0];

wire signed [47:0] wv_p_term = rv_p_term >>> PI_SHIFT;
wire signed [47:0] wv_i_step = rv_i_step >>> PI_SHIFT;
wire signed [47:0] wv_pid_raw = wv_p_term + rv_i_acc;
wire signed [47:0] wv_pid = (wv_pid_raw > PID_MAX) ? PID_MAX :
                            (wv_pid_raw < PID_MIN) ? PID_MIN :
                            wv_pid_raw;

wire signed [47:0] wv_ff_ext = {34'd0, o_ff_base};
wire signed [47:0] wv_u_calc = wv_ff_ext + wv_pid;
wire signed [47:0] wv_u_min  = {34'd0, rv_ctrl_min};
wire signed [47:0] wv_u_max  = {34'd0, rv_ctrl_max};
wire w_sat_high = (wv_u_calc > wv_u_max);
wire w_sat_low  = (wv_u_calc < wv_u_min);
wire w_hold_int = rv_hold | (w_sat_high & (rv_error > 23'sd0)) |
                            (w_sat_low  & (rv_error < 23'sd0));
wire signed [47:0] wv_i_next = rv_i_acc + wv_i_step;

always @(posedge i_sys_clk or negedge i_rst_n) begin
    if (!i_rst_n) begin
        rv_state <= FSM_IDLE;
        rv_delay <= 4'd0;
        rv_ff_a <= 24'd0;
        rv_ff_b <= 22'd0;
        rv_ff_off <= 16'd0;
        rv_ff_sum <= 27'd0;
        rv_ctrl_min <= 14'd0;
        rv_ctrl_max <= 14'd0;
        rv_kp_raw <= 16'd0;
        rv_ki_raw <= 16'd0;
        rv_scale <= 24'd0;
        rv_kp_a <= 16'd0;
        rv_ki_a <= 16'd0;
        rv_kp_corr <= 24'd0;
        rv_ki_corr <= 24'd0;
        rv_error <= 23'sd0;
        rv_pid_a <= 25'sd0;
        rv_pid_b <= 23'sd0;
        rv_p_term <= 47'sd0;
        rv_i_step <= 47'sd0;
        rv_i_acc <= 48'sd0;
        rv_pid_result <= 33'sd0;
        rv_clear <= 1'b0;
        rv_hold <= 1'b0;
        o_done <= 1'b0;
        o_sat_high <= 1'b0;
        o_sat_low <= 1'b0;
        o_control <= 14'd0;
        o_ff_base <= 14'd0;
        o_pid_correction <= 33'sd0;
    end
    else begin
        case (rv_state)
        FSM_IDLE: begin
            o_done <= 1'b0;
            rv_delay <= 4'd0;
            if (i_update) begin
                rv_ff_a <= i_ff_gain;
                rv_ff_b <= i_meas_input;
                rv_ff_off <= i_ff_offset;
                rv_ctrl_min <= i_ctrl_min;
                rv_ctrl_max <= i_ctrl_max;
                rv_error <= {1'b0, i_reference} - {1'b0, i_meas_output};
                rv_kp_raw <= i_Kp;
                rv_ki_raw <= i_Ki;
                rv_scale <= i_scale_factor;
                rv_clear <= i_clear;
                rv_hold <= i_hold;
                rv_state <= FSM_FF_CAL;
            end
        end

        FSM_FF_CAL: begin
            if (rv_delay < MULT_WAIT)
                rv_delay <= rv_delay + 1'b1;
            else begin
                rv_delay <= 4'd0;
                rv_ff_sum <= wv_ff_sum;
                rv_state <= FSM_FF_CLAMP;
            end
        end

        FSM_FF_CLAMP: begin
            o_ff_base <= wv_ff_clamped;
            rv_kp_a <= rv_kp_raw;
            rv_ki_a <= rv_ki_raw;
            rv_delay <= 4'd0;
            rv_state <= FSM_SCALE_CAL;
        end

        FSM_SCALE_CAL: begin
            if (rv_delay < MULT_WAIT)
                rv_delay <= rv_delay + 1'b1;
            else begin
                rv_delay <= 4'd0;
                rv_kp_corr <= wv_kp_sat;
                rv_ki_corr <= wv_ki_sat;
                rv_state <= FSM_PID_P_LATCH;
            end
        end

        FSM_PID_P_LATCH: begin
            rv_pid_a <= {1'b0, rv_kp_corr};
            rv_pid_b <= rv_error;
            rv_delay <= 4'd0;
            rv_state <= FSM_PID_P_CAL;
        end

        FSM_PID_P_CAL: begin
            if (rv_delay < MULT_WAIT)
                rv_delay <= rv_delay + 1'b1;
            else begin
                rv_delay <= 4'd0;
                rv_p_term <= wv_pid_prod;
                rv_state <= FSM_PID_I_LATCH;
            end
        end

        FSM_PID_I_LATCH: begin
            rv_pid_a <= {1'b0, rv_ki_corr};
            rv_pid_b <= rv_error;
            rv_delay <= 4'd0;
            rv_state <= FSM_PID_I_CAL;
        end

        FSM_PID_I_CAL: begin
            if (rv_delay < MULT_WAIT)
                rv_delay <= rv_delay + 1'b1;
            else begin
                rv_delay <= 4'd0;
                rv_i_step <= wv_pid_prod;
                rv_state <= FSM_PID_OUT;
            end
        end

        FSM_PID_OUT: begin
            rv_pid_result <= wv_pid[32:0];
            o_pid_correction <= wv_pid[32:0];
            o_sat_high <= w_sat_high;
            o_sat_low <= w_sat_low;
            o_control <= w_sat_high ? rv_ctrl_max :
                         (w_sat_low ? rv_ctrl_min : wv_u_calc[13:0]);
            if (rv_clear || rv_ki_corr == 24'd0)
                rv_i_acc <= 48'sd0;
            else if (w_hold_int)
                rv_i_acc <= rv_i_acc;
            else if (wv_i_next > I_ACC_MAX)
                rv_i_acc <= I_ACC_MAX;
            else if (wv_i_next < I_ACC_MIN)
                rv_i_acc <= I_ACC_MIN;
            else
                rv_i_acc <= wv_i_next;
            o_done <= 1'b1;
            rv_state <= FSM_IDLE;
        end

        default: rv_state <= FSM_IDLE;
        endcase
    end
end

endmodule
