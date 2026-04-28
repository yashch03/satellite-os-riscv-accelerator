// tb_pcpi_activations.v (v8.1 - Perfected Handshake Timing, Syntax Clean)
`timescale 1ns / 1ps
module tb_pcpi_activations;
    reg clk,resetn,pcpi_valid;
    reg [31:0] pcpi_insn,pcpi_rs1,pcpi_rs2;
    wire pcpi_wr,pcpi_wait,pcpi_ready;
    wire [31:0] pcpi_rd;

    pcpi_activations dut(.clk(clk),.resetn(resetn),
        .pcpi_valid(pcpi_valid),.pcpi_insn(pcpi_insn),
        .pcpi_rs1(pcpi_rs1),.pcpi_rs2(pcpi_rs2),
        .pcpi_wr(pcpi_wr),.pcpi_rd(pcpi_rd),
        .pcpi_wait(pcpi_wait),.pcpi_ready(pcpi_ready));

    initial clk=0; always #5 clk=~clk;

    localparam [31:0] FP_ZERO=32'h0,FP_MAX=32'h7FFFFFFF,FP_MIN=32'h80000000;
    localparam [31:0] INSN_RELU ={7'b0000000,5'd2,5'd1,3'b000,5'd3,7'b0101011};
    localparam [31:0] INSN_LRELU={7'b0000001,5'd2,5'd1,3'b000,5'd3,7'b0101011};
    localparam [31:0] INSN_SIGM ={7'b0000010,5'd2,5'd1,3'b000,5'd3,7'b0101011};
    localparam [31:0] INSN_TANH ={7'b0000011,5'd2,5'd1,3'b000,5'd3,7'b0101011};

    integer pass_count,fail_count,test_num;
    reg [31:0] result;

    function real q2r; input [31:0] q;
        begin q2r=$itor($signed(q))/65536.0; end 
    endfunction
    
    function [31:0] r2q; input real r;
        begin r2q=$rtoi(r*65536.0); end 
    endfunction

    task run_insn;
        input [31:0] insn,rs1,rs2;
        integer to;
        reg got_result;
        begin
            @(negedge clk);
            pcpi_valid=1;
            pcpi_insn=insn; pcpi_rs1=rs1; pcpi_rs2=rs2;
            to=0;
            got_result=0;
            
            // Standard Verilog loop without SystemVerilog 'break'
            while(to<500 && !got_result) begin
                @(posedge clk);
                #1; // MAGIC FIX: Sample immediately AFTER non-blocking assignments settle
                if(pcpi_ready) begin
                    result=pcpi_rd;
                    got_result=1;
                end
                to=to+1;
            end
            
            if(to>=500) begin $display("TIMEOUT"); result=32'hDEAD; end
            
            // Drop valid immediately to prevent FSM from starting a ghost calculation
            pcpi_valid=0; pcpi_insn=0; pcpi_rs1=0; pcpi_rs2=0;
            repeat(3) @(posedge clk);
        end
    endtask

    task chk;
        input [239:0] name; input real exp,tol;
        real got,err;
        begin
            test_num=test_num+1;
            got=q2r(result); err=got-exp; if(err<0)err=-err;
            if(err<=tol) begin
                $display("  [PASS] %2d: %s Got:%f Exp:%f",test_num,name,got,exp);
                pass_count=pass_count+1;
            end else begin
                $display("  [FAIL] %2d: %s Got:%f Exp:%f Err:%f",test_num,name,got,exp,err);
                fail_count=fail_count+1;
            end
        end
    endtask

    initial begin
        $dumpfile("tb.vcd");
        $dumpvars(0,tb_pcpi_activations);
        pass_count=0; fail_count=0; test_num=0;
        resetn=0; pcpi_valid=0; pcpi_insn=0; pcpi_rs1=0; pcpi_rs2=0;
        repeat(6) @(posedge clk); resetn=1; repeat(3) @(posedge clk);

        $display("\n=== PCPI Activations Testbench v8.1 ===\n");

        $display("--- RELU ---");
        run_insn(INSN_RELU,r2q( 2.5),  FP_ZERO); chk("RELU( 2.5)   ", 2.5,    0.001);
        run_insn(INSN_RELU,r2q( 0.001),FP_ZERO); chk("RELU( 0.001) ", 0.001,  0.001);
        run_insn(INSN_RELU,r2q(100.0), FP_ZERO); chk("RELU( 100.0) ", 100.0,  0.002);
        run_insn(INSN_RELU,r2q(-2.5),  FP_ZERO); chk("RELU(-2.5)   ", 0.0,    0.001);
        run_insn(INSN_RELU,r2q(-100.0),FP_ZERO); chk("RELU(-100.0) ", 0.0,    0.001);
        run_insn(INSN_RELU,FP_ZERO,    FP_ZERO); chk("RELU( 0.0)   ", 0.0,    0.001);
        run_insn(INSN_RELU,FP_MAX,     FP_ZERO); chk("RELU(INT_MAX)", 32767.9, 0.1);
        run_insn(INSN_RELU,FP_MIN,     FP_ZERO); chk("RELU(INT_MIN)", 0.0,    0.001);

        $display("--- L_RELU ---");
        run_insn(INSN_LRELU,r2q( 3.0), FP_ZERO);    chk("LRELU( 3.0,def)  ", 3.0,    0.001);
        run_insn(INSN_LRELU,r2q(-4.0), FP_ZERO);    chk("LRELU(-4.0,def)  ",-0.5,   0.001);
        run_insn(INSN_LRELU,r2q(-1.0), FP_ZERO);    chk("LRELU(-1.0,def)  ",-0.125, 0.001);
        run_insn(INSN_LRELU,FP_ZERO,   FP_ZERO);    chk("LRELU( 0.0,def)  ", 0.0,   0.001);
        run_insn(INSN_LRELU,r2q(-5.0), r2q(0.2));   chk("LRELU(-5,a=0.2)  ",-1.0,  0.002);
        run_insn(INSN_LRELU,r2q(-10.0),r2q(0.01));  chk("LRELU(-10,a=0.01)",-0.1,  0.002);
        run_insn(INSN_LRELU,r2q( 5.0), r2q(0.5));   chk("LRELU( 5,a=0.5)  ", 5.0,  0.001);

        $display("--- TANH ---");
        run_insn(INSN_TANH,FP_ZERO,   FP_ZERO); chk("TANH( 0.0)   ", 0.0,       0.002);
        run_insn(INSN_TANH,r2q( 1.0), FP_ZERO); chk("TANH( 1.0)   ", 0.76159,   0.002);
        run_insn(INSN_TANH,r2q(-1.0), FP_ZERO); chk("TANH(-1.0)   ",-0.76159,   0.002);
        run_insn(INSN_TANH,r2q( 0.5), FP_ZERO); chk("TANH( 0.5)   ", 0.46211,   0.002);
        run_insn(INSN_TANH,r2q( 2.0), FP_ZERO); chk("TANH( 2.0)   ", 0.96402,   0.002);
        run_insn(INSN_TANH,r2q(-2.0), FP_ZERO); chk("TANH(-2.0)   ",-0.96402,   0.002);
        run_insn(INSN_TANH,r2q( 3.0), FP_ZERO); chk("TANH( 3.0)   ", 0.99505,   0.002);
        run_insn(INSN_TANH,r2q( 5.0), FP_ZERO); chk("TANH( 5.0)sat", 1.0,       0.002);
        run_insn(INSN_TANH,r2q(-5.0), FP_ZERO); chk("TANH(-5.0)sat",-1.0,      0.002);

        $display("--- SIGMOID ---");
        run_insn(INSN_SIGM,FP_ZERO,   FP_ZERO); chk("SIGM( 0.0)   ", 0.5,     0.002);
        run_insn(INSN_SIGM,r2q( 1.0), FP_ZERO); chk("SIGM( 1.0)   ", 0.73105, 0.002);
        run_insn(INSN_SIGM,r2q(-1.0), FP_ZERO); chk("SIGM(-1.0)   ", 0.26894, 0.002);
        run_insn(INSN_SIGM,r2q( 2.0), FP_ZERO); chk("SIGM( 2.0)   ", 0.88079, 0.002);
        run_insn(INSN_SIGM,r2q(-2.0), FP_ZERO); chk("SIGM(-2.0)   ", 0.11920, 0.002);
        run_insn(INSN_SIGM,r2q( 5.0), FP_ZERO); chk("SIGM( 5.0)   ", 0.9933,  0.005);
        run_insn(INSN_SIGM,r2q(-5.0), FP_ZERO); chk("SIGM(-5.0)   ", 0.0066,  0.005);
        run_insn(INSN_SIGM,r2q( 0.5), FP_ZERO); chk("SIGM( 0.5)   ", 0.62245, 0.002);
        run_insn(INSN_SIGM,r2q(-0.5), FP_ZERO); chk("SIGM(-0.5)   ", 0.37754, 0.002);
        run_insn(INSN_SIGM,FP_MIN,    FP_ZERO); chk("SIGM(INT_MIN) ", 0.0,    0.01);
        run_insn(INSN_SIGM,FP_MAX,    FP_ZERO); chk("SIGM(INT_MAX) ", 1.0,    0.01);

        $display("\n=== PASSED:%0d FAILED:%0d TOTAL:%0d ===",
                 pass_count,fail_count,pass_count+fail_count);
        
        if(fail_count==0) $display("ALL TESTS PASSED - READY FOR RESUME");
        else $display("SOME TESTS FAILED");
        #200; $finish;
    end
    initial begin #20000000; $display("WATCHDOG"); $finish; end
endmodule