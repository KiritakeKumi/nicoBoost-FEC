// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
`include "../rtl/fec_protocol.svh"
module tb_fec_queue_shell;
  logic clk=0,rst=1,descriptor_valid=0,descriptor_ready,completion_valid,completion_ready=1;
  logic [1023:0] descriptor_data='0;
  logic [511:0] completion_data,held_completion;
  always #5 clk=~clk;
  fec_queue_shell dut(.*);
  task automatic submit(input [7:0] op,input [15:0] z,input [31:0] src_len,dst_len,e,ncb,input [7:0] mode);
    begin
      descriptor_data='0;
      descriptor_data[0 +: 32]=32'h56463950; descriptor_data[32 +: 16]=16'd1;
      descriptor_data[48 +: 8]=op; descriptor_data[64 +: 64]=64'h1122334455667788;
      descriptor_data[128 +: 64]=64'h1000; descriptor_data[192 +: 64]=64'h2000;
      descriptor_data[256 +: 32]=src_len; descriptor_data[288 +: 32]=dst_len;
      descriptor_data[320 +: 8]=8'd1; descriptor_data[328 +: 16]=z;
      descriptor_data[352 +: 32]=e; descriptor_data[384 +: 32]=ncb;
      descriptor_data[432 +: 8]=8'd1; descriptor_data[448 +: 8]=mode;
      descriptor_data[456 +: 16]=16'h0100; descriptor_data[472 +: 8]=0;
      descriptor_data[480 +: 16]=0; descriptor_data[496 +: 8]=0;
      descriptor_valid=1; @(posedge clk); #1;
      if(!completion_valid) $fatal; descriptor_valid=0;
    end
  endtask
  initial begin
    #1; if(descriptor_ready!==0) $fatal; repeat(2) @(posedge clk); rst=0;
    submit(8'd1,16'd2,32'd6,32'd1,32'd8,32'd132,8'd1);
    if(completion_data[48 +: 8]!==0 || completion_data[128 +: 32]!==1) $fatal;
    completion_ready=0; @(posedge clk); #1; held_completion=completion_data; @(posedge clk); #1;
    if(completion_data!==held_completion) $fatal; completion_ready=1; @(posedge clk); #1;
    submit(8'd2,16'd2,32'd8,32'd6,32'd8,32'd132,8'd1);
    if(completion_data[48 +: 8]!==2 || completion_data[128 +: 32]!==0) $fatal;
    @(posedge clk); #1; submit(8'd1,16'd3,32'd9,32'd16777216,32'd134217728,32'd198,8'd1);
    if(completion_data[48 +: 8]!==2 || completion_data[128 +: 32]!==0) $fatal;
    $display("FEC_QUEUE_PASS"); $finish;
  end
endmodule
