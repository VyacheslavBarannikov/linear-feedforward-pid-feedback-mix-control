`timescale 1ns / 1ps

// Piecewise-constant gain scheduling lookup.
// THRESH holds N_SEG ascending thresholds; FACTOR holds N_SEG+1 coefficients.
module gain_schedule #(
    parameter integer N_SEG    = 1,
    parameter integer REF_W    = 22,
    parameter integer FACTOR_W = 24,
    parameter [REF_W*N_SEG-1:0]       THRESH = {N_SEG{REF_W'd0}},
    parameter [FACTOR_W*(N_SEG+1)-1:0] FACTOR = {(N_SEG+1){FACTOR_W'd1}}
)(
    input  wire [REF_W-1:0]    i_ref,
    output reg  [FACTOR_W-1:0] o_factor
);

    integer k;

    always @(*) begin
        o_factor = FACTOR[FACTOR_W-1:0];
        for (k = 0; k < N_SEG; k = k + 1) begin
            if (i_ref >= THRESH[k*REF_W +: REF_W])
                o_factor = FACTOR[(k+1)*FACTOR_W +: FACTOR_W];
        end
    end

endmodule
