`timescale 1ns/1ps
module tb;
    reg clk=0, resetn=0, request=0; always #5 clk=~clk;
    reg small_mode=0, yodd=1, avgm=0; reg [7:0] half=2;
    reg vsync=0; wire [7:0] cam_d;
    wire rck,wrst,rrst,oe,writing,wr,busy; wire [31:0] tdata; wire tvalid,tlast; reg tready=1;
    camera_axis dut(clk,resetn,request,1'b1,yodd,small_mode,avgm,half,vsync,cam_d,rck,wrst,rrst,oe,writing,wr,busy,tdata,tvalid,tlast,tready);
    // FIFO read-side model
    reg [7:0] mem [0:153599]; integer ptr=0; reg [7:0] dout=0; assign cam_d=dout;
    always @(posedge rck) begin
        if(!rrst) begin ptr=0; dout=mem[0]; end
        else begin ptr=ptr+1; dout=mem[ptr]; end
    end
    function [7:0] Y; input integer x,y; Y=(x*3+y*7+(x*y))&8'hff; endfunction
    integer x,y,i,errors,count,words; reg [7:0] got [0:153599];
    // random backpressure
    always @(posedge clk) tready <= ($random & 3)!=0;
    always @(posedge clk) if(tvalid && tready) begin
        got[count]=tdata[7:0]; got[count+1]=tdata[15:8]; got[count+2]=tdata[23:16]; got[count+3]=tdata[31:24];
        count=count+4; words=words+1;
        if(tlast) $display("tlast at word %0d (bytes %0d)", words, count);
    end
    task frame; begin
        request<=1; @(posedge clk); request<=0;
        repeat(20) @(posedge clk); vsync<=1; repeat(20) @(posedge clk); vsync<=0;   // start of written frame
        repeat(200) @(posedge clk); vsync<=1; repeat(20) @(posedge clk); vsync<=0;  // end -> read
        wait(!busy); repeat(10) @(posedge clk);
    end endtask
    integer ex, s;
    reg [3:0] ps=0; always @(posedge clk) if(dut.state!=ps) begin ps=dut.state; if(ps<7 || ps==9) $display("%0t state %0d byte %0d", $time, ps, dut.byte_index); end
    initial begin
        for(y=0;y<240;y=y+1) for(x=0;x<320;x=x+2) begin
            i=(y*320+x)*2;
            mem[i]=8'h80+x[3:0]; mem[i+1]=Y(x,y); mem[i+2]=8'h40+y[3:0]; mem[i+3]=Y(x+1,y);
        end
        repeat(5) @(posedge clk); resetn=1; repeat(5) @(posedge clk);
        // full mode
        count=0; words=0; small_mode<=0; frame;
        errors=0; for(i=0;i<153600;i=i+1) if(got[i]!==mem[i]) errors=errors+1;
        $display("FULL: bytes=%0d errors=%0d", count, errors);
        // small mode, Y odd
        count=0; words=0; small_mode<=1; yodd<=1; half<=2; @(posedge clk); frame;
        errors=0;
        for(y=0;y<120;y=y+1) for(x=0;x<160;x=x+1) begin
            s=Y(2*x,2*y)+Y(2*x+1,2*y)+Y(2*x,2*y+1)+Y(2*x+1,2*y+1);
            ex=(s+2)>>2;
            if(got[y*160+x]!==ex[7:0]) begin if(errors<5) $display("mismatch x=%0d y=%0d got=%0d exp=%0d",x,y,got[y*160+x],ex); errors=errors+1; end
        end
        $display("SMALL(y_odd=1, half=0->50): bytes=%0d errors=%0d", count, errors);
        count=0; words=0; small_mode<=0; avgm<=1; half<=2; @(posedge clk); frame;
        errors=0;
        for(i=0;i<16384;i=i+1) begin
            s=mem[8*i]+mem[8*i+1]+mem[8*i+2]+mem[8*i+3]+mem[8*i+4]+mem[8*i+5]+mem[8*i+6]+mem[8*i+7];
            ex=(s+4)>>3;
            if(got[i]!==ex[7:0]) begin if(errors<5) $display("avg mismatch %0d got=%0d exp=%0d",i,got[i],ex); errors=errors+1; end
        end
        $display("AVG8: bytes=%0d errors=%0d", count, errors);
        // back to full mode after avg (pointer reset check)
        count=0; words=0; avgm<=0; @(posedge clk); frame;
        errors=0; for(i=0;i<153600;i=i+1) if(got[i]!==mem[i]) errors=errors+1;
        $display("FULL after AVG: bytes=%0d errors=%0d", count, errors);
        $finish;
    end
    // RCK period check
    realtime t0; integer n_rck=0;
    always @(posedge rck) begin if(n_rck==10) t0=$realtime; if(n_rck==20) $display("RCK period %0.1f ns (half=%0d)", ($realtime-t0)/10, dut.half); n_rck=n_rck+1; end
    always @(posedge clk) if(request) n_rck=0;
endmodule
