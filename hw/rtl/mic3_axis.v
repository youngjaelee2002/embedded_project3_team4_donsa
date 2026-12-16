module mic3_axis #(
    parameter HALF_PERIOD = 49,
    parameter FRAMES = 256
)(
    input wire clk, input wire resetn,
    input wire mic_l, mic_r, mic_b,
    output reg sck, ws,
    output reg [31:0] tdata, output reg tvalid, tlast,
    input wire tready,
    output reg [31:0] drops
);
    integer divider;
    reg [5:0] slot;
    reg [23:0] left_word, right_word, back_word;
    reg [23:0] samples [0:2];
    reg [1:0] word_index;
    integer frame_index;
    reg busy;
    always @(posedge clk) begin
        if (!resetn) begin
            sck<=0; ws<=0; slot<=0; divider<=0;
            left_word<=0; right_word<=0; back_word<=0;
            tdata<=0; tvalid<=0; tlast<=0; drops<=0;
            word_index<=0; frame_index<=0; busy<=0;
        end else begin
            if (divider==HALF_PERIOD-1) begin
                divider<=0;
                sck<=~sck;
                if(sck) begin
                    slot<=slot+1'b1;
                    if(slot==31) ws<=1;
                    if(slot==63) ws<=0;
                end else if(slot>=1 && slot<=24) begin
                    left_word<={left_word[22:0],mic_l};
                    right_word<={right_word[22:0],mic_r};
                    back_word<={back_word[22:0],mic_b};
                    if(slot==24) begin
                        if(busy) drops<=drops+1'b1;
                        else begin
                            samples[0]<={left_word[22:0],mic_l};
                            samples[1]<={right_word[22:0],mic_r};
                            samples[2]<={back_word[22:0],mic_b};
                            busy<=1;
                            word_index<=0;
                        end
                    end
                end
            end else divider<=divider+1;
            if(tvalid && tready) begin
                tvalid<=0;
                if(word_index==2) begin
                    busy<=0;
                    frame_index<=(frame_index==FRAMES-1)?0:frame_index+1;
                end else word_index<=word_index+1'b1;
            end else if(busy && !tvalid) begin
                tdata<={{8{samples[word_index][23]}},samples[word_index]};
                tlast<=word_index==2 && frame_index==FRAMES-1;
                tvalid<=1;
            end
        end
    end
endmodule
