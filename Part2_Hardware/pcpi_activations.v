// =============================================================================
// pcpi_activations.v  (v9 - Domain Extended Hyperbolic CORDIC)
// PCPI Coprocessor for ML Activation Functions on PicoRV32
//
// Key fix: Expanded CORDIC convergence domain from 1.118 to 3.86 by 
// prepending five extra i=1 iterations. Recomputed inverse gain (K_inv).
// =============================================================================

`default_nettype none
`timescale 1ns / 1ps

module pcpi_activations (
    input  wire        clk,
    input  wire        resetn,
    input  wire        pcpi_valid,
    input  wire [31:0] pcpi_insn,
    input  wire [31:0] pcpi_rs1,
    input  wire [31:0] pcpi_rs2,
    output reg         pcpi_wr,
    output reg  [31:0] pcpi_rd,
    output reg         pcpi_wait,
    output reg         pcpi_ready
);

    wire [6:0] opcode = pcpi_insn[6:0];
    wire [2:0] funct3 = pcpi_insn[14:12];
    wire [6:0] funct7 = pcpi_insn[31:25];

    wire is_our_insn = pcpi_valid && (opcode == 7'b0101011) && (funct3 == 3'b000);
    wire is_relu     = is_our_insn && (funct7 == 7'b0000000);
    wire is_lrelu    = is_our_insn && (funct7 == 7'b0000001);
    wire is_sigmoid  = is_our_insn && (funct7 == 7'b0000010);
    wire is_tanh     = is_our_insn && (funct7 == 7'b0000011);

    localparam signed [31:0] FP_ONE     = 32'h00010000;
    localparam signed [31:0] FP_NEG_ONE = 32'hFFFF0000;
    localparam signed [31:0] FP_HALF    = 32'h00008000;
    localparam signed [31:0] FP_ZERO    = 32'h00000000;
    
    // NEW: Recomputed K_inv for 23-step extended sequence (2.47875)
    localparam signed [31:0] FP_K_H_INV = 32'h00027A8F; 
    // NEW: Clamping boundary expanded to 3.86
    localparam signed [31:0] TANH_CLAMP = 32'h0003DC28;
    localparam signed [31:0] INT32_MAX  = 32'h7FFFFFFF;
    localparam signed [31:0] INT32_MIN  = 32'h80000000;

    // Extended Domain Shift Sequence (23 iterations)
    reg [4:0] shift_seq [0:22];
    reg signed [31:0] atanh_lut [0:22];
    initial begin
        shift_seq[ 0]=1;  atanh_lut[ 0]=32'h00008C9F; // Domain Extension
        shift_seq[ 1]=1;  atanh_lut[ 1]=32'h00008C9F; // Domain Extension
        shift_seq[ 2]=1;  atanh_lut[ 2]=32'h00008C9F; // Domain Extension
        shift_seq[ 3]=1;  atanh_lut[ 3]=32'h00008C9F; // Domain Extension
        shift_seq[ 4]=1;  atanh_lut[ 4]=32'h00008C9F; // Domain Extension
        shift_seq[ 5]=1;  atanh_lut[ 5]=32'h00008C9F; // Base iteration
        shift_seq[ 6]=2;  atanh_lut[ 6]=32'h00004163;
        shift_seq[ 7]=3;  atanh_lut[ 7]=32'h0000202B;
        shift_seq[ 8]=4;  atanh_lut[ 8]=32'h00001005;
        shift_seq[ 9]=4;  atanh_lut[ 9]=32'h00001005; // Hyperbolic repeat 4
        shift_seq[10]=5;  atanh_lut[10]=32'h00000801;
        shift_seq[11]=6;  atanh_lut[11]=32'h00000400;
        shift_seq[12]=7;  atanh_lut[12]=32'h00000200;
        shift_seq[13]=8;  atanh_lut[13]=32'h00000100;
        shift_seq[14]=9;  atanh_lut[14]=32'h00000080;
        shift_seq[15]=10; atanh_lut[15]=32'h00000040;
        shift_seq[16]=11; atanh_lut[16]=32'h00000020;
        shift_seq[17]=12; atanh_lut[17]=32'h00000010;
        shift_seq[18]=13; atanh_lut[18]=32'h00000008;
        shift_seq[19]=13; atanh_lut[19]=32'h00000008; // Hyperbolic repeat 13
        shift_seq[20]=14; atanh_lut[20]=32'h00000004;
        shift_seq[21]=15; atanh_lut[21]=32'h00000002;
        shift_seq[22]=16; atanh_lut[22]=32'h00000001;
    end

    function signed [31:0] sat_add;
        input signed [31:0] a, b;
        reg signed [32:0] full;
        begin
            full = {a[31], a} + {b[31], b};
            if      (full[32:31] == 2'b01) sat_add = INT32_MAX;
            else if (full[32:31] == 2'b10) sat_add = INT32_MIN;
            else                           sat_add = full[31:0];
        end
    endfunction

    function signed [31:0] sat_sub;
        input signed [31:0] a, b;
        reg signed [32:0] full;
        begin
            full = {a[31], a} - {b[31], b};
            if      (full[32:31] == 2'b01) sat_sub = INT32_MAX;
            else if (full[32:31] == 2'b10) sat_sub = INT32_MIN;
            else                           sat_sub = full[31:0];
        end
    endfunction

    localparam ST_IDLE         = 4'd0;
    localparam ST_RELU         = 4'd1;
    localparam ST_LRELU_CALC   = 4'd2;
    localparam ST_LRELU_OUT    = 4'd3;
    localparam ST_CORDIC_INIT  = 4'd4;
    localparam ST_CORDIC_ITER  = 4'd5;
    localparam ST_CORDIC_GAIN  = 4'd6;
    localparam ST_SIGMOID_POST = 4'd7;
    localparam ST_TANH_OUT     = 4'd8;
    localparam ST_SIGM_OUT     = 4'd9;

    reg [3:0]  state;
    reg [4:0]  iter; // 5 bits is perfect (holds up to 31)
    reg signed [31:0] cordic_x, cordic_y, cordic_z;
    reg doing_sigmoid, input_negative;
    
    reg signed [31:0] rs1_reg, rs2_reg;
    reg               sigmoid_reg;

    reg signed [31:0] abs_input, clamped;
    reg signed [31:0] x_shift, y_shift, x_new, y_new, z_new;
    reg signed [63:0] num64;
    reg signed [31:0] tanh_result, half_tanh, sig_out;
    reg signed [63:0] mul64;
    reg signed [31:0] lrelu_calc;

    always @(posedge clk) begin
        if (!resetn) begin
            state          <= ST_IDLE;
            pcpi_wr        <= 0; pcpi_rd  <= 0;
            pcpi_wait      <= 0; pcpi_ready <= 0;
            iter           <= 0;
            cordic_x       <= 0; cordic_y <= 0; cordic_z <= 0;
            doing_sigmoid  <= 0;
            input_negative <= 0;
            rs1_reg        <= 0; rs2_reg  <= 0;
            sigmoid_reg    <= 0; lrelu_calc <= 0;
        end else begin
            pcpi_ready <= 0;
            pcpi_wr    <= 0;

            case (state)
                ST_IDLE: begin
                    pcpi_wait <= 0;
                    if (is_our_insn) begin
                        rs1_reg     <= $signed(pcpi_rs1);
                        rs2_reg     <= $signed(pcpi_rs2);
                        sigmoid_reg <= is_sigmoid;
                        pcpi_wait   <= 1;
                        
                        if      (is_relu)  state <= ST_RELU;
                        else if (is_lrelu) state <= ST_LRELU_CALC;
                        else               state <= ST_CORDIC_INIT;
                    end
                end

                ST_RELU: begin
                    pcpi_rd    <= ($signed(rs1_reg) > $signed(FP_ZERO)) ? rs1_reg : FP_ZERO;
                    pcpi_wr    <= 1; pcpi_ready <= 1; pcpi_wait <= 0;
                    state      <= ST_IDLE;
                end

                ST_LRELU_CALC: begin
                    if ($signed(rs1_reg) >= $signed(FP_ZERO)) begin
                        lrelu_calc <= rs1_reg;
                    end else if (rs2_reg != FP_ZERO) begin
                        mul64      = $signed(rs1_reg) * $signed(rs2_reg);
                        mul64      = mul64 >>> 16;
                        if      (mul64 > 64'sh000000007FFFFFFF) lrelu_calc <= INT32_MAX;
                        else if (mul64 < -64'sh0000000080000000) lrelu_calc <= INT32_MIN;
                        else                                     lrelu_calc <= mul64[31:0];
                    end else begin
                        lrelu_calc <= $signed(rs1_reg) >>> 3;
                    end
                    state <= ST_LRELU_OUT;
                end

                ST_LRELU_OUT: begin
                    pcpi_rd    <= lrelu_calc;
                    pcpi_wr    <= 1; pcpi_ready <= 1; pcpi_wait <= 0;
                    state      <= ST_IDLE;
                end

                ST_CORDIC_INIT: begin
                    doing_sigmoid  <= sigmoid_reg;
                    input_negative <= rs1_reg[31];

                    if (rs1_reg[31]) abs_input = sat_sub(FP_ZERO, rs1_reg);
                    else             abs_input = rs1_reg;

                    if (sigmoid_reg) abs_input = $signed(abs_input) >>> 1;

                    if ($signed(abs_input) > $signed(TANH_CLAMP)) clamped = TANH_CLAMP;
                    else                                           clamped = abs_input;

                    cordic_x <= FP_K_H_INV;
                    cordic_y <= FP_ZERO;
                    cordic_z <= clamped;
                    iter     <= 0;
                    state    <= ST_CORDIC_ITER;
                end

                ST_CORDIC_ITER: begin
                    x_shift = $signed(cordic_x) >>> shift_seq[iter];
                    y_shift = $signed(cordic_y) >>> shift_seq[iter];

                    if ($signed(cordic_z) >= $signed(FP_ZERO)) begin
                        x_new = sat_add(cordic_x, y_shift);
                        y_new = sat_add(cordic_y, x_shift);
                        z_new = sat_sub(cordic_z, atanh_lut[iter]);
                    end else begin
                        x_new = sat_sub(cordic_x, y_shift);
                        y_new = sat_sub(cordic_y, x_shift);
                        z_new = sat_add(cordic_z, atanh_lut[iter]);
                    end

                    cordic_x <= x_new;
                    cordic_y <= y_new;
                    cordic_z <= z_new;

                    if (iter == 5'd22) state <= ST_CORDIC_GAIN; // Extended to 23 steps
                    else               iter  <= iter + 1;
                end

                ST_CORDIC_GAIN: begin
                    num64       = $signed(cordic_y) <<< 16;
                    tanh_result = $signed(num64) / $signed(cordic_x);

                    if ($signed(tanh_result) > $signed(FP_ONE))     tanh_result = FP_ONE;
                    if ($signed(tanh_result) < $signed(FP_NEG_ONE)) tanh_result = FP_NEG_ONE;
                    
                    if (input_negative) tanh_result = sat_sub(FP_ZERO, tanh_result);

                    pcpi_rd  <= tanh_result;
                    cordic_y <= tanh_result; 
                    
                    if (doing_sigmoid) state <= ST_SIGMOID_POST;
                    else               state <= ST_TANH_OUT;
                end

                ST_TANH_OUT: begin
                    pcpi_wr    <= 1;
                    pcpi_ready <= 1; pcpi_wait <= 0;
                    state      <= ST_IDLE;
                end

                ST_SIGMOID_POST: begin
                    half_tanh = $signed(cordic_y) >>> 1;
                    sig_out   = sat_add(half_tanh, FP_HALF);

                    if ($signed(sig_out) > $signed(FP_ONE))  sig_out = FP_ONE;
                    if ($signed(sig_out) < $signed(FP_ZERO)) sig_out = FP_ZERO;

                    pcpi_rd <= sig_out;
                    state   <= ST_SIGM_OUT;
                end

                ST_SIGM_OUT: begin
                    pcpi_wr    <= 1;
                    pcpi_ready <= 1; pcpi_wait <= 0;
                    state      <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
`default_nettype wire