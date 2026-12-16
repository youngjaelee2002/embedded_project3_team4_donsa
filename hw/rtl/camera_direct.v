// OV7670 WITHOUT FIFO (direct parallel port) -> 320x240 Y (grey) -> AXI-Stream (AXI DMA S2MM).
// donsa camdirect, 2026-12-14.
//
// * xclk: clk / 4 = 25 MHz to the sensor (OV7670 XCLK 10..48 MHz), always running (the sensor's
//   SCCB also needs it).
// * The firmware slows the sensor down with CLKRC (e.g. 0x07: ~2 frames/s, PCLK well below
//   1 MHz), so pclk, href, vsync and d are simply OVERSAMPLED with clk (100 MHz): no pclk clock
//   domain, long jumper wires are fine. Every input passes a 2-FF synchroniser and a glitch
//   filter (a level counts only after FILT equal samples).
// * Data: YUV422 UYVY, one byte per pclk rising edge while href is high, 640 bytes per line.
//   y_odd = 1: Y is the odd byte (UYVY, default), 0: even byte. Only Y is kept: 320 per line.
// * A request (pulse) captures the next whole frame: wait for vsync high, then for vsync low
//   (= frame start), store 240 lines, stop at the next vsync high.
// * Exactly OUT_BYTES are always streamed so the DMA always completes: 76,800 picture bytes
//   (missing bytes are padded with 0, extra bytes dropped) + a 16-byte trailer:
//     word0 0xCA3D1EC7 (magic)
//     word1 lines seen (16) | frames timeout flag (bit 31)
//     word2 bytes of the shortest line (16) | longest line << 16
//     word3 flags: bit0 padded, bit1 bytes dropped (too many), bit2 stream overrun (tready low)
// * busy = not idle; writing = capturing lines (for the status register).
module camera_direct #(
    parameter WIDTH = 320,
    parameter HEIGHT = 240,
    parameter FILT = 4
)(
    input wire clk, resetn, request, y_odd,
    input wire vsync_in, href_in, pclk_in,
    input wire [7:0] d_in,
    output wire xclk,
    output wire busy, output reg writing,
    output reg [31:0] tdata, output reg tvalid, tlast,
    input wire tready
);
    localparam PIC_BYTES = WIDTH * HEIGHT;            // 76800
    localparam PIC_WORDS = PIC_BYTES / 4;             // 19200
    localparam OUT_WORDS = PIC_WORDS + 4;             // + trailer
    localparam LINE_BYTES = WIDTH * 2;                // 640

    // ---------------------------------------------------------------- XCLK 25 MHz
    reg [1:0] xdiv;
    always @(posedge clk) xdiv <= resetn ? xdiv + 1'b1 : 2'd0;
    assign xclk = xdiv[1];

    // ---------------------------------------------------------------- input synchronisers
    (* ASYNC_REG = "TRUE" *) reg [10:0] s1, s2;       // {d[7:0], pclk, href, vsync}
    always @(posedge clk) begin
        s1 <= {d_in, pclk_in, href_in, vsync_in};
        s2 <= s1;
    end
    // glitch filters for the three control lines
    reg [2:0] level;                                   // filtered {pclk, href, vsync}
    reg [3:0] cnt0, cnt1, cnt2;
    always @(posedge clk) begin
        if (!resetn) begin level <= 0; cnt0 <= 0; cnt1 <= 0; cnt2 <= 0; end
        else begin
            if (s2[0] == level[0]) cnt0 <= 0; else if (cnt0 == FILT - 1) begin level[0] <= s2[0]; cnt0 <= 0; end else cnt0 <= cnt0 + 1'b1;
            if (s2[1] == level[1]) cnt1 <= 0; else if (cnt1 == FILT - 1) begin level[1] <= s2[1]; cnt1 <= 0; end else cnt1 <= cnt1 + 1'b1;
            if (s2[2] == level[2]) cnt2 <= 0; else if (cnt2 == FILT - 1) begin level[2] <= s2[2]; cnt2 <= 0; end else cnt2 <= cnt2 + 1'b1;
        end
    end
    wire vs = level[0], hr = level[1], pc = level[2];
    // data delayed like the filtered pclk (FILT samples), sampled at the filtered rising edge:
    // the sensor changes data on the falling edge, so it is stable here
    reg [7:0] dpipe [0:FILT];
    integer k;
    always @(posedge clk) begin
        dpipe[0] <= s2[10:3];
        for (k = 1; k <= FILT; k = k + 1) dpipe[k] <= dpipe[k - 1];
    end
    reg pc_prev, hr_prev, vs_prev;
    always @(posedge clk) begin pc_prev <= pc; hr_prev <= hr; vs_prev <= vs; end
    wire pc_rise = pc && !pc_prev;
    wire vs_rise = vs && !vs_prev, vs_fall = !vs && vs_prev;
    wire hr_fall = !hr && hr_prev;

    // ---------------------------------------------------------------- capture FSM
    localparam IDLE = 0, WAIT_VS_HIGH = 1, WAIT_VS_LOW = 2, LINES = 3, PAD = 4, TRAILER = 5;
    reg [2:0] state;
    assign busy = state != IDLE;
    reg mode_y_odd;
    reg [10:0] col;                // byte in the current line
    reg [9:0] lines;
    reg [10:0] min_line, max_line;
    reg [16:0] words_out;          // words handed to the stream
    reg [23:0] pack;               // collected Y bytes
    reg [1:0] lane;
    reg padded, dropped, overrun;
    reg [2:0] tr;                  // trailer word index
    reg [31:0] watchdog;           // 3 s at 100 MHz without finishing -> pad out

    // push one 32-bit word (picture or trailer); overrun if the previous one is still waiting
    task push(input [31:0] w, input last);
        begin
            if (tvalid && !tready) overrun <= 1'b1;
            else begin tdata <= w; tvalid <= 1'b1; tlast <= last; words_out <= words_out + 1'b1; end
        end
    endtask

    always @(posedge clk) begin
        if (!resetn) begin
            state <= IDLE; writing <= 0; tvalid <= 0; tlast <= 0; tdata <= 0;
            col <= 0; lines <= 0; min_line <= 11'h7ff; max_line <= 0; words_out <= 0;
            pack <= 0; lane <= 0; padded <= 0; dropped <= 0; overrun <= 0; tr <= 0;
            watchdog <= 0; mode_y_odd <= 1;
        end else begin
            if (tvalid && tready) begin tvalid <= 1'b0; tlast <= 1'b0; end
            if (state != IDLE) watchdog <= watchdog + 1'b1;
            case (state)
            IDLE: if (request) begin
                    mode_y_odd <= y_odd; watchdog <= 0;
                    col <= 0; lines <= 0; min_line <= 11'h7ff; max_line <= 0; words_out <= 0;
                    lane <= 0; padded <= 0; dropped <= 0; overrun <= 0; tr <= 0;
                    state <= WAIT_VS_HIGH;
                end
            WAIT_VS_HIGH: if (vs) state <= WAIT_VS_LOW;
                    else if (watchdog > 32'd300_000_000) state <= PAD;
            WAIT_VS_LOW: if (vs_fall) begin state <= LINES; writing <= 1'b1; end
                    else if (watchdog > 32'd300_000_000) state <= PAD;
            LINES: begin
                    if (hr && pc_rise) begin
                        if (col[0] == mode_y_odd) begin                  // a Y byte
                            if (words_out >= PIC_WORDS || col >= LINE_BYTES || lines >= HEIGHT)
                                dropped <= 1'b1;
                            else if (lane == 2'd3) begin
                                push({dpipe[FILT], pack}, 1'b0);
                                lane <= 0;
                            end else begin
                                pack[8 * lane +: 8] <= dpipe[FILT];
                                lane <= lane + 1'b1;
                            end
                        end
                        col <= col + 1'b1;
                    end
                    if (hr_fall) begin                                   // end of a line
                        lines <= lines + 1'b1;
                        if (col < min_line) min_line <= col;
                        if (col > max_line) max_line <= col;
                        col <= 0;
                    end
                    if (vs_rise || watchdog > 32'd300_000_000) begin     // end of the frame
                        writing <= 1'b0;
                        state <= PAD;
                    end
                end
            PAD: begin                                                   // fill up to PIC_WORDS
                    writing <= 1'b0;
                    if (words_out < PIC_WORDS) begin
                        if (!(tvalid && !tready)) begin padded <= 1'b1; push(32'd0, 1'b0); end
                    end else state <= TRAILER;
                end
            TRAILER: if (!(tvalid && !tready)) begin
                    case (tr)
                        3'd0: push(32'hCA3D1EC7, 1'b0);
                        3'd1: push({(watchdog > 32'd300_000_000), 15'd0, 6'd0, lines}, 1'b0);
                        3'd2: push({5'd0, max_line, 5'd0, min_line}, 1'b0);
                        default: push({29'd0, overrun, dropped, padded}, 1'b1);
                    endcase
                    if (tr == 3'd3) state <= IDLE;
                    tr <= tr + 1'b1;
                end
            default: state <= IDLE;
            endcase
        end
    end
endmodule
