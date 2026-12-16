// OV7670 + AL422B FIFO reader -> AXI-Stream (to AXI DMA S2MM).
// v2: runtime RCK speed, optional 160x120 Y-only output (2x2 average).
//
// ctl inputs (latched when a capture is requested):
//   wr_active_high : FIFO WR polarity
//   y_odd          : 1 = Y is the odd byte of each pixel pair (UYVY), 0 = even byte (YUYV)
//   small_mode     : 0 = full 320x240 YUV422 (153600 B), 1 = 160x120 Y, 2x2 average (19200 B)
//   avg_mode       : 1 = robust mode: every 8 consecutive FIFO bytes are averaged into one
//                    output byte (phase independent, tolerant to dropped FIFO bytes);
//                    the first AVG_BYTES outputs are streamed, then the read stops.
//   rck_half       : RCK half period in clk cycles. 0 = 50 (1 MHz @100 MHz), 1 -> 2, else value.
//                    RCK = clk / (2 * rck_half), e.g. 5 -> 10 MHz, 2 -> 25 MHz.
// The FIFO is always read completely (153600 bytes); in small mode only the averaged
// luminance is streamed out.
module camera_axis #(
    parameter WIDTH = 320,
    parameter HEIGHT = 240,
    parameter FRAME_BYTES = WIDTH*HEIGHT*2,
    parameter DEFAULT_HALF = 50,
    parameter AVG_BYTES = 16384
)(
    input wire clk, resetn, request, wr_active_high,
    input wire y_odd, small_mode, avg_mode,
    input wire [7:0] rck_half,
    input wire vsync, input wire [7:0] cam_d,
    output reg rck, wrst, rrst, oe, writing,
    output wire wr, output wire busy,
    output reg [31:0] tdata, output reg tvalid, tlast,
    input wire tready
);
    localparam IDLE=0, WAIT_VS=1, RESET_W=2, WAIT_END=3, CAPTURE=4,
               RESET_R_LOW=5, RESET_R_HIGH=6, READ_LOW=7, READ_HIGH=8, FINAL=9;
    localparam LINE_BYTES = WIDTH*2;
    localparam SMALL_W = WIDTH/2;
    localparam SMALL_BYTES = (WIDTH/2)*(HEIGHT/2);
    localparam [7:0] DEFAULT_HALF8 = DEFAULT_HALF;

    reg [3:0] state;
    reg sync_a, sync_b, previous_vs;
    reg [7:0] half;
    reg mode_small, mode_y_odd, mode_avg;
    reg [10:0] avg_acc;        // sum of up to 8 bytes
    reg [2:0]  avg_cnt;
    integer divider, byte_index, watchdog;
    reg [31:0] word_data;

    // small-mode bookkeeping
    reg [10:0] col;            // byte position inside a camera line (0..LINE_BYTES-1)
    reg [8:0]  row;            // camera line (0..HEIGHT-1)
    reg [7:0]  first_y;        // even pixel Y of the current horizontal pair
    reg [9:0]  line_sum [0:SMALL_W-1];   // horizontal pair sums of the even row
    reg [1:0]  out_lane;
    integer    out_count;

    wire [8:0] pixel_x = col[10:1];          // 0..WIDTH-1
    wire [7:0] small_x = pixel_x[8:1];       // 0..SMALL_W-1
    wire       is_y    = (col[0] == mode_y_odd);
    wire [8:0] pair_sum = {1'b0, first_y} + {1'b0, cam_d};
    wire [10:0] avg_sum8 = avg_acc + {3'b0,cam_d} + 11'd4;   // rounded sum of 8 bytes
    wire [9:0] quad_sum = line_sum[small_x] + {1'b0, pair_sum} + 10'd2;

    assign wr = writing ? wr_active_high : !wr_active_high;
    assign busy = state!=IDLE;

    always @(posedge clk) begin
        if(!resetn) begin
            state<=IDLE; sync_a<=0; sync_b<=0; previous_vs<=0;
            rck<=0; wrst<=1; rrst<=1; oe<=1; writing<=0;
            divider<=0; byte_index<=0; watchdog<=0; word_data<=0;
            tdata<=0; tvalid<=0; tlast<=0;
            half<=DEFAULT_HALF8; mode_small<=0; mode_y_odd<=0; mode_avg<=0; avg_acc<=0; avg_cnt<=0;
            col<=0; row<=0; first_y<=0; out_lane<=0; out_count<=0;
        end else begin
            sync_a<=vsync; sync_b<=sync_a; previous_vs<=sync_b;
            if(tvalid && tready) tvalid<=0;
            if(state!=IDLE) watchdog<=watchdog+1;
            if(watchdog>=100000000) begin
                state<=IDLE; rck<=0; wrst<=1; rrst<=1; oe<=1; writing<=0;
                watchdog<=0; tvalid<=0;
            end else case(state)
                IDLE: if(request) begin
                    watchdog<=0; state<=WAIT_VS;
                    half <= (rck_half==8'd0) ? DEFAULT_HALF8 : ((rck_half<8'd2) ? 8'd2 : rck_half);
                    mode_small<=small_mode; mode_y_odd<=y_odd; mode_avg<=avg_mode;
                end
                WAIT_VS: if(sync_b && !previous_vs) begin wrst<=0; state<=RESET_W; end
                RESET_W: if(!sync_b) begin wrst<=1; writing<=1; state<=CAPTURE; end
                CAPTURE: if(sync_b && !previous_vs) begin
                    writing<=0; rrst<=0; oe<=0; divider<=0; rck<=0; state<=RESET_R_LOW;
                end
                RESET_R_LOW: if(divider==half-1) begin
                    divider<=0; rck<=1; state<=RESET_R_HIGH;
                end else divider<=divider+1;
                RESET_R_HIGH: if(divider==half-1) begin
                    divider<=0; rck<=0; rrst<=1; byte_index<=0; state<=READ_LOW;
                    col<=0; row<=0; out_lane<=0; out_count<=0; avg_acc<=0; avg_cnt<=0;
                end else divider<=divider+1;
                READ_LOW: if(!tvalid) begin
                    if(divider==half-1) begin
                        divider<=0;
                        if(mode_avg) begin
                            // robust mode: average 8 consecutive bytes
                            if(avg_cnt==3'd7) begin
                                if(out_lane==3) begin
                                    tdata<={avg_sum8[10:3],word_data[23:0]}; tvalid<=1;
                                    tlast<=out_count==AVG_BYTES-1;
                                end else word_data[8*out_lane +: 8]<=avg_sum8[10:3];
                                out_lane<=out_lane+1'b1;
                                out_count<=out_count+1;
                                avg_acc<=0;
                            end else avg_acc<=avg_acc+{3'b0,cam_d};
                            avg_cnt<=avg_cnt+1'b1;
                        end else if(!mode_small) begin
                            // full frame: pack 4 bytes per word, as in v1
                            if(byte_index[1:0]==3) begin
                                tdata<={cam_d,word_data[23:0]}; tvalid<=1;
                                tlast<=byte_index==FRAME_BYTES-1;
                            end else word_data[8*byte_index[1:0] +: 8]<=cam_d;
                        end else if(is_y) begin
                            // 160x120: average each 2x2 block of Y
                            if(!pixel_x[0]) first_y<=cam_d;
                            else if(!row[0]) line_sum[small_x]<={1'b0,pair_sum};
                            else begin
                                if(out_lane==3) begin
                                    tdata<={quad_sum[9:2],word_data[23:0]}; tvalid<=1;
                                    tlast<=out_count==SMALL_BYTES-1;
                                end else word_data[8*out_lane +: 8]<=quad_sum[9:2];
                                out_lane<=out_lane+1'b1;
                                out_count<=out_count+1;
                            end
                        end
                        // camera line position
                        if(col==LINE_BYTES-1) begin col<=0; row<=row+1'b1; end
                        else col<=col+1'b1;
                        if(byte_index==FRAME_BYTES-1 ||
                           (mode_avg && avg_cnt==3'd7 && out_count==AVG_BYTES-1)) state<=FINAL;
                        else begin byte_index<=byte_index+1; rck<=1; state<=READ_HIGH; end
                    end else divider<=divider+1;
                end
                READ_HIGH: if(divider==half-1) begin
                    divider<=0; rck<=0; state<=READ_LOW;
                end else divider<=divider+1;
                FINAL: if(!tvalid) begin oe<=1; state<=IDLE; end
                default: state<=IDLE;
            endcase
        end
    end
endmodule
