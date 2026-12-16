module frontend(
    input wire clk, resetn,
    input wire mic_l, mic_r, mic_b, cam_vsync,
    input wire [7:0] cam_d,
    input wire urgent_event,
    input wire [31:0] ctl,
    output wire mic_sck, mic_ws, cam_rck, cam_wrst, cam_rrst, cam_oe, cam_wr,
    input wire [31:0] monitor_ctl,
    output wire event_irq, alarm_led,
    output reg [31:0] event_latency,
    output wire [31:0] status,
    output wire [31:0] a_tdata, v_tdata,
    output wire a_tvalid, a_tlast, v_tvalid, v_tlast,
    input wire a_tready, v_tready
);
    wire busy, writing;
    wire [31:0] drops;
    (* ASYNC_REG = "TRUE" *) reg evt0, evt1;
    reg evt_prev, alarm_prev, event_seen;
    reg [31:0] cycles, event_cycle;
    assign event_irq=evt1;
    assign alarm_led=monitor_ctl[0];
    always @(posedge clk)
      if(!resetn) begin evt0<=0; evt1<=0; end
      else begin evt0<=urgent_event; evt1<=evt0; end
    always @(posedge clk) begin
        if(!resetn) begin
            evt_prev<=0; alarm_prev<=0; cycles<=0; event_cycle<=0; event_latency<=0; event_seen<=0;
        end else begin
            cycles<=cycles+1'b1;
            evt_prev<=evt1; alarm_prev<=alarm_led;
            if(evt1 && !evt_prev) begin
                event_cycle<=cycles;
                event_seen<=1;
            end
            if(alarm_led && !alarm_prev && event_seen) begin
                event_latency<=cycles-event_cycle;
                event_seen<=0;
            end
        end
    end
    assign status={drops[27:0],1'b0,evt1,writing,busy};
    mic3_axis audio(clk,resetn,mic_l,mic_r,mic_b,mic_sck,mic_ws,
                    a_tdata,a_tvalid,a_tlast,a_tready,drops);
    // ctl[0] capture request, ctl[1] FIFO WR polarity, ctl[2] Y on odd byte (UYVY),
    // ctl[3] 160x120 Y-only mode, ctl[4] robust 8-byte average mode (16384 B),
    // ctl[15:8] RCK half period (0 = default 1 MHz)
    camera_axis video(clk,resetn,ctl[0],ctl[1],ctl[2],ctl[3],ctl[4],ctl[15:8],cam_vsync,cam_d,
                      cam_rck,cam_wrst,cam_rrst,cam_oe,writing,cam_wr,busy,
                      v_tdata,v_tvalid,v_tlast,v_tready);
endmodule
