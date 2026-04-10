`timescale 1ns / 1ps

module uart_dilithium_system #(
    parameter CLK_FREQ  = 100_000_000, 
    parameter BAUD_RATE = 115200,     
    
    // 恢复你原始的正确长度参数
    parameter M_WORDS   = 8,          // Message: 32 bytes (8 words)
    parameter PK_WORDS  = 328,        // PK: 1312 bytes (328 words)
    parameter SIG_WORDS = 605         // SIG: 2420 bytes (605 words)
)(
    input  wire sys_clk_p, 
    input  wire sys_clk_n,
    input  wire rst_n,
    input  wire uart_rxd,
    output wire uart_txd
);


    wire clk;   // 内部 50MHz 核心时钟
    wire locked;    // PLL 锁定信号，高电平表示时钟已稳定
    
    // 注意：Xilinx Clocking Wizard IP 的 reset 默认是高电平有效
    // 所以我们将低电平有效的 ext_rst_n 取反后接入
//    clk_wiz_0 u_clk_wiz (
//        .clk_in1  (sys_clk),
//        .reset    (~ext_rst_n), 
//        .clk_out1 (clk),
//        .locked   (locked)
//    );
      clk_wiz_0 u_clk_wiz
   (
    // Clock out ports
    .clk_out1(clk),     // output clk_out1
    // Status and control signals
    .reset(~rst_n), // input reset
    .locked(locked),       // output locked
   // Clock in ports
    .clk_in1_p(sys_clk_p),    // input clk_in1_p
    .clk_in1_n(sys_clk_n));    // input clk_in1_n
    // ==========================================
    // 1. UART 底层实例化 (保留了抗干扰和稳定采样)
    // ==========================================
    wire [7:0] rx_data;
    wire       rx_valid;
    reg  [7:0] tx_data;
    reg        tx_valid;
    wire       tx_ready;

    uart_rx #( .CLK_FREQ(CLK_FREQ), .BAUD_RATE(BAUD_RATE) ) u_uart_rx (
        .clk(clk), .rst_n(rst_n), .rx(uart_rxd), .rx_data(rx_data), .rx_valid(rx_valid)
    );

    uart_tx #( .CLK_FREQ(CLK_FREQ), .BAUD_RATE(BAUD_RATE) ) u_uart_tx (
        .clk(clk), .rst_n(rst_n), .tx_data(tx_data), .tx_valid(tx_valid), .tx_ready(tx_ready), .tx(uart_txd)
    );

    // ==========================================
    // 2. ASCII 转 Hex 及 原生直接拼接 (对齐 MATLAB 预处理)
    // ==========================================
    wire is_hex = (rx_data >= "0" && rx_data <= "9") ||
                  (rx_data >= "a" && rx_data <= "f") ||
                  (rx_data >= "A" && rx_data <= "F");

    wire [3:0] hex_val = (rx_data >= "0" && rx_data <= "9") ? (rx_data - "0") :
                         (rx_data >= "a" && rx_data <= "f") ? (rx_data - "a" + 10) :
                         (rx_data >= "A" && rx_data <= "F") ? (rx_data - "A" + 10) : 4'd0;

    reg [31:0] word_buf;
    reg [2:0]  hex_cnt;
    reg        word_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            word_buf <= 32'd0;
            hex_cnt  <= 3'd0;
            word_valid <= 1'b0;
        end else begin
            word_valid <= 1'b0; 
            if (rx_valid && is_hex) begin
                // 【核心修改】：去除所有复杂的字节翻转，直接使用最原始的左移拼接
                // 这与 $readmemh 读取文本时的行为100%一致
                word_buf <= {word_buf[27:0], hex_val};
                
                if (hex_cnt == 3'd7) begin
                    hex_cnt <= 3'd0;
                    word_valid <= 1'b1; 
                end else begin
                    hex_cnt <= hex_cnt + 1'b1;
                end
            end
        end
    end

    // ==========================================
    // 3. 接收路由状态机 (带自动复位，恢复 M 的接收)
    // ==========================================
    localparam RX_M     = 3'd0, RX_PK = 3'd1, RX_SIG = 3'd2;
    localparam RX_START = 3'd3, RX_WAIT = 3'd4, RX_DONE = 3'd5;
    
    reg [2:0]  rx_state;
    reg [15:0] word_cnt;

    reg [255:0] m_reg;
    reg         pk_valid_reg;
    reg [8:0]   pk_addr_reg;
    reg         sig_valid_reg;
    reg [9:0]   sig_addr_reg;
    reg         verify_start_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_state <= RX_M;
            word_cnt <= 16'd0;
            m_reg    <= 256'd0;
            pk_valid_reg <= 1'b0; pk_addr_reg <= 9'd0;
            sig_valid_reg <= 1'b0; sig_addr_reg <= 10'd0;
            verify_start_reg <= 1'b0;
        end else begin
            pk_valid_reg <= 1'b0; sig_valid_reg <= 1'b0;

            case (rx_state)
                RX_M: begin
                    if (word_valid) begin
                        // 恢复标准的左移接收 Message
                        m_reg <= {m_reg[223:0], word_buf}; 
                        if (word_cnt == M_WORDS - 1) begin
                            word_cnt <= 16'd0; rx_state <= RX_PK;
                        end else word_cnt <= word_cnt + 1'b1;
                    end
                end
                RX_PK: begin
                    if (word_valid) begin
                        pk_valid_reg <= 1'b1; pk_addr_reg <= word_cnt[8:0];
                        if (word_cnt == PK_WORDS - 1) begin
                            word_cnt <= 16'd0; rx_state <= RX_SIG;
                        end else word_cnt <= word_cnt + 1'b1;
                    end
                end
                RX_SIG: begin
                    if (word_valid) begin
                        sig_valid_reg <= 1'b1; sig_addr_reg <= word_cnt[9:0];
                        if (word_cnt == SIG_WORDS - 1) begin
                            word_cnt <= 16'd0; rx_state <= RX_START;
                        end else word_cnt <= word_cnt + 1'b1;
                    end
                end
                RX_START: begin
                    verify_start_reg <= 1'b1; 
                    rx_state <= RX_WAIT;
                end
                RX_WAIT: begin
                    verify_start_reg <= 1'b0; // 【规范化】：立刻拉低，产生一个干净的 1 拍启动脉冲
                    if (verify_done) begin
                        rx_state <= RX_DONE;
                    end
                end
                RX_DONE: begin
                    if (!verify_done) begin
                        word_cnt <= 16'd0;
                        rx_state <= RX_M; // 自动复位，准备下一次完整的 M -> PK -> SIG 接收
                    end
                end
            endcase
        end
    end

    // ==========================================
    // 4. 验签顶层连接
    // ==========================================
    wire         verify_done;
    wire         verify_success;
    wire [255:0] c_tilde_unpacked;
    wire [255:0] c_tilde_calculated;

    dilithium_verify_wrapper u_wrapper (
        .clk                 (clk),
        .rst_n               (rst_n),
        .i_start             (verify_start_reg),
        .i_M                 (m_reg),
        .i_pk_en             (1'b1),
        .i_sig_en            (1'b1),
        .i_pk_valid          (pk_valid_reg),
        .i_pk_addr           (pk_addr_reg),
        .i_pk_data           (word_buf),
        .i_sig_valid         (sig_valid_reg),
        .i_sig_addr          (sig_addr_reg),
        .i_sig_data          (word_buf),
        .o_done              (verify_done),
        .o_verify_success    (verify_success),
        .o_c_tilde_unpacked  (c_tilde_unpacked),
        .o_c_tilde_calculated(c_tilde_calculated)
    );

    // ==========================================
    // 5. TX 打印输出状态机 (标准打印)
    // ==========================================
    localparam [19*8-1:0] STR_UNPACKED = "Unpacked c_tilde:\r\n";
    localparam [23*8-1:0] STR_CALC     = "\r\nCalculated c_tilde:\r\n";
    localparam [16*8-1:0] STR_PASS     = "\r\nResult: PASS\r\n\r\n";
    localparam [16*8-1:0] STR_FAIL     = "\r\nResult: FAIL\r\n\r\n";

    localparam TX_IDLE = 3'd0, TX_STR1 = 3'd1, TX_DATA1 = 3'd2, TX_STR2 = 3'd3, 
               TX_DATA2 = 3'd4, TX_RESULT = 3'd5, TX_DONE = 3'd6;

    reg [2:0] tx_state;
    reg [6:0] char_cnt;
    reg       locked_success; // 【新增】：属于串口模块自己的安全锁存器

    function [7:0] hex2ascii(input [3:0] hex);
        begin
            if (hex <= 9) hex2ascii = "0" + hex;
            else          hex2ascii = "A" + (hex - 10);
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_state <= TX_IDLE;
            tx_valid <= 1'b0;
            char_cnt <= 7'd0;
            locked_success <= 1'b0; // 复位清零
        end else begin
            case (tx_state)
                TX_IDLE: begin
                    tx_valid <= 1'b0;
                    if (verify_done) begin
                        locked_success <= verify_success; // 【核心修复】：在 done 脉冲出现的瞬间，把成功标志锁死！
                        tx_state <= TX_STR1; 
                        char_cnt <= 0;
                    end
                end
                TX_STR1: begin
                    if (tx_ready && !tx_valid) begin
                        tx_data  <= STR_UNPACKED[((18 - char_cnt) * 8) +: 8];
                        tx_valid <= 1'b1;
                        if (char_cnt == 18) begin tx_state <= TX_DATA1; char_cnt <= 0; end
                        else char_cnt <= char_cnt + 1;
                    end else tx_valid <= 1'b0;
                end
                TX_DATA1: begin
                    if (tx_ready && !tx_valid) begin
                        // 恢复原生顺序的高位到低位打印，不再作任何映射调整
                        tx_data  <= hex2ascii(c_tilde_unpacked[((63 - char_cnt) * 4) +: 4]);
                        tx_valid <= 1'b1;
                        if (char_cnt == 63) begin tx_state <= TX_STR2; char_cnt <= 0; end
                        else char_cnt <= char_cnt + 1;
                    end else tx_valid <= 1'b0;
                end
                TX_STR2: begin
                    if (tx_ready && !tx_valid) begin
                        tx_data  <= STR_CALC[((22 - char_cnt) * 8) +: 8];
                        tx_valid <= 1'b1;
                        if (char_cnt == 22) begin tx_state <= TX_DATA2; char_cnt <= 0; end
                        else char_cnt <= char_cnt + 1;
                    end else tx_valid <= 1'b0;
                end
                TX_DATA2: begin
                    if (tx_ready && !tx_valid) begin
                        // 恢复原生顺序的高位到低位打印
                        tx_data  <= hex2ascii(c_tilde_calculated[((63 - char_cnt) * 4) +: 4]);
                        tx_valid <= 1'b1;
                        if (char_cnt == 63) begin tx_state <= TX_RESULT; char_cnt <= 0; end
                        else char_cnt <= char_cnt + 1;
                    end else tx_valid <= 1'b0;
                end
                TX_RESULT: begin
                    if (tx_ready && !tx_valid) begin
                        // 【核心修复】：使用锁存的 locked_success 进行判断，无视顶层模块是否已经被清零
                        tx_data  <= locked_success ? STR_PASS[((15 - char_cnt) * 8) +: 8] : STR_FAIL[((15 - char_cnt) * 8) +: 8];
                        tx_valid <= 1'b1;
                        if (char_cnt == 15) begin tx_state <= TX_DONE; char_cnt <= 0; end
                        else char_cnt <= char_cnt + 1;
                    end else tx_valid <= 1'b0;
                end
                TX_DONE: begin
                    tx_valid <= 1'b0;
                    tx_state <= TX_IDLE; 
                end
            endcase
        end
    end
endmodule

// =========================================================================
// 稳定版 UART 驱动子模块 (直接粘在末尾即可)
// =========================================================================
module uart_rx #(
    parameter CLK_FREQ  = 100_000_000,
    parameter BAUD_RATE = 115200
)(
    input  wire       clk, input  wire       rst_n, input  wire       rx,
    output reg  [7:0] rx_data, output reg        rx_valid
);
    localparam CLK_PER_BIT = CLK_FREQ / BAUD_RATE;
    reg [2:0] rx_sync;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) rx_sync <= 3'b111; else rx_sync <= {rx_sync[1:0], rx};
    end
    wire rx_in = rx_sync[2];
    reg [15:0] clk_cnt; reg [3:0]  bit_cnt; reg [7:0]  shift_reg; reg receiving;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin clk_cnt <= 0; bit_cnt <= 0; receiving <= 0; rx_valid <= 0; rx_data <= 0; end
        else begin
            rx_valid <= 0;
            if (!receiving) begin
                if (!rx_in) begin receiving <= 1; clk_cnt <= 0; bit_cnt <= 0; end
            end else begin
                if (clk_cnt < CLK_PER_BIT - 1) begin
                    clk_cnt <= clk_cnt + 1;
                    if (clk_cnt == CLK_PER_BIT / 2) begin
                        if (bit_cnt == 0) begin
                            if (rx_in) receiving <= 0;
                        end else if (bit_cnt <= 8) begin
                            shift_reg <= {rx_in, shift_reg[7:1]};
                        end else begin
                            receiving <= 0; rx_data <= shift_reg; rx_valid <= 1;
                        end
                    end
                end else begin
                    clk_cnt <= 0;
                    if (bit_cnt < 9) bit_cnt <= bit_cnt + 1;
                end
            end
        end
    end
endmodule

module uart_tx #(
    parameter CLK_FREQ  = 100_000_000,
    parameter BAUD_RATE = 115200
)(
    input  wire       clk, input  wire       rst_n, input  wire [7:0] tx_data,
    input  wire       tx_valid, output reg        tx_ready, output reg        tx
);
    localparam CLK_PER_BIT = CLK_FREQ / BAUD_RATE;
    reg [15:0] clk_cnt; reg [3:0]  bit_cnt; reg [9:0]  shift_reg;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin clk_cnt <= 0; bit_cnt <= 0; tx <= 1; tx_ready <= 1; shift_reg <= 10'h3FF; end
        else begin
            if (tx_ready) begin
                if (tx_valid) begin shift_reg <= {1'b1, tx_data, 1'b0}; tx_ready <= 0; clk_cnt <= 0; bit_cnt <= 0; end
            end else begin
                if (clk_cnt == CLK_PER_BIT - 1) begin
                    clk_cnt <= 0; tx <= shift_reg[0]; shift_reg <= {1'b1, shift_reg[9:1]};
                    if (bit_cnt == 9) tx_ready <= 1; else bit_cnt <= bit_cnt + 1;
                end else clk_cnt <= clk_cnt + 1;
            end
        end
    end
endmodule