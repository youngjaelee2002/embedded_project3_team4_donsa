module display(
    input wire sys_clk, pixel_clk, resetn,
    input wire [31:0] control,
    output reg [23:0] rgb,
    output reg de, hsync, vsync
);
    (* ram_style="block" *) reg [7:0] frame [0:4799];
    reg wr_seen;
    wire wr=control[31];
    wire [12:0] wr_address=control[20:8];
    always @(posedge sys_clk) begin
        if(!resetn) wr_seen<=0;
        else begin
            wr_seen<=wr;
            if(wr && !wr_seen && wr_address<4800) frame[wr_address]<=control[7:0];
        end
    end

    reg [9:0] x,y;
    reg [7:0] pixel;
    reg [2:0] metadata_0,metadata_1;
    wire [12:0] address=80*y[8:3]+x[9:3];
    always @(posedge pixel_clk) begin
        if(!resetn) begin
            x<=0;y<=0;pixel<=0;de<=0;hsync<=1;vsync<=1;
            metadata_0<=0;metadata_1<=0;rgb<=0;
        end else begin
            if(x==799) begin x<=0;y<=(y==524)?0:y+1'b1; end
            else x<=x+1'b1;
            pixel<=frame[(x<640 && y<480)?address:0];
            metadata_0<={(x<640 && y<480),!(x>=656 && x<752),!(y>=490 && y<492)};
            metadata_1<=metadata_0;
            {de,hsync,vsync}<=metadata_1;
            // Digilent rgb2dvi vid_pData is R/B/G; all grayscale channels share value.
            if(pixel==8'hff) rgb<=24'hff0000;
            else if(pixel==8'hfe) rgb<=24'hff00ff;
            else rgb<={pixel,pixel,pixel};
        end
    end
endmodule
