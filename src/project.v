`default_nettype none

// =============================================================================
// 1) Module principal Tiny Tapeout (top_module)
// =============================================================================
module tt_um_risc_proc (
    input  wire [7:0] ui_in,    // Entrées dédiées (ui_in[1:0] choisit la sortie)
    output wire [7:0] uo_out,   // Sorties dédiées (observation du processeur)
    input  wire [7:0] uio_in,   // Bidirectionnelles : entrée (non utilisées)
    output wire [7:0] uio_out,  // Bidirectionnelles : sortie (forcées à 0)
    output wire [7:0] uio_oe,   // Bidirectionnelles : direction (0 = entrée)
    input  wire       ena,      // Toujours à 1 quand alimenté (requis par Tiny Tapeout)
    input  wire       clk,      // Horloge système
    input  wire       rst_n     // Reset synchrone actif à l'état bas
);

    // Broches bidirectionnelles inutilisées : forcées à 0
    assign uio_out = 8'b0;
    assign uio_oe  = 8'b0;

    // Signaux de debug internes issus du CPU
    wire [7:0] proc_QA;
    wire [7:0] proc_QB;
    wire       dbg_W;
    wire [3:0] dbg_Rd;
    wire [7:0] dbg_data;
    wire       dbg_stall;

    // DATA_ADDR_BITS = 4 -> 16 octets de RAM (couvre Mem[0..15], donc Mem[10])
    // DATA_ADDR_BITS = 8 -> 256 octets de RAM (nécessite une tuile beaucoup plus grande)
    RISCProc #(
        .DATA_ADDR_BITS(4)
    ) u_risc_proc (
        .proc_RST  (rst_n),
        .proc_CLK  (clk),
        .proc_QA   (proc_QA),
        .proc_QB   (proc_QB),
        .dbg_W     (dbg_W),
        .dbg_Rd    (dbg_Rd),
        .dbg_data  (dbg_data),
        .dbg_stall (dbg_stall)
    );

    // Sélection de la sortie sur uo_out[7:0] :
    //   ui_in[1:0] = 2'b00 -> dbg_data (valeur écrite en WB : R1..R12)
    //   ui_in[1:0] = 2'b01 -> proc_QA  (lecture registre A)
    //   ui_in[1:0] = 2'b10 -> proc_QB  (lecture registre B)
    //   ui_in[1:0] = 2'b11 -> {2'b00, dbg_stall, dbg_W, dbg_Rd}
    assign uo_out = (ui_in[1:0] == 2'b00) ? dbg_data :
                    (ui_in[1:0] == 2'b01) ? proc_QA  :
                    (ui_in[1:0] == 2'b10) ? proc_QB  :
                                            {2'b00, dbg_stall, dbg_W, dbg_Rd};

    wire _unused = &{ena, ui_in[7:2], uio_in, 1'b0};

endmodule

// =============================================================================
// 2) Processeur RISC 5 étages avec pipeline (format Tableau 1)
// =============================================================================
module RISCProc #(
    parameter DATA_ADDR_BITS = 4
) (
    input  wire       proc_RST,
    input  wire       proc_CLK,
    output wire [7:0] proc_QA,
    output wire [7:0] proc_QB,
    output wire       dbg_W,
    output wire [3:0] dbg_Rd,
    output wire [7:0] dbg_data,
    output wire       dbg_stall
);

    localparam [7:0] OP_NOP   = 8'h00;
    localparam [7:0] OP_ADD   = 8'h01;
    localparam [7:0] OP_MUL   = 8'h02;
    localparam [7:0] OP_SOU   = 8'h03;
    localparam [7:0] OP_COP   = 8'h05;
    localparam [7:0] OP_AFC   = 8'h06;
    localparam [7:0] OP_LOAD  = 8'h07;
    localparam [7:0] OP_STORE = 8'h08;
    localparam [7:0] OP_AND   = 8'h14;
    localparam [7:0] OP_OR    = 8'h15;
    localparam [7:0] OP_XOR   = 8'h16;
    localparam [7:0] OP_NOT   = 8'h17;

    localparam [2:0] ALU_NOP  = 3'b000;
    localparam [2:0] ALU_ADD  = 3'b001;
    localparam [2:0] ALU_MUL  = 3'b010;
    localparam [2:0] ALU_SUB  = 3'b011;
    localparam [2:0] ALU_AND  = 3'b100;
    localparam [2:0] ALU_OR   = 3'b101;
    localparam [2:0] ALU_XOR  = 3'b110;
    localparam [2:0] ALU_NOT  = 3'b111;

    // Étage LI
    reg  [7:0]  PC;
    wire [7:0]  pc_addr;
    wire [31:0] out_INSTR_IM;

    // Étage LI/DI (la sortie synchrone de la ROM sert de registre LI/DI)
    wire [7:0] OP_lidi = out_INSTR_IM[31:24];
    wire [7:0] A_lidi  = out_INSTR_IM[23:16];
    wire [7:0] B_lidi  = out_INSTR_IM[15:8];
    wire [7:0] C_lidi  = out_INSTR_IM[7:0];

    reg  [3:0] rf_adr_A;
    reg  [3:0] rf_adr_B;
    reg        uses_A;
    reg        uses_B;
    reg        wb_lidi;
    reg        mem_rw_lidi;
    reg  [2:0] alu_op_lidi;

    wire [7:0] reg_QA;
    wire [7:0] reg_QB;
    reg        stall;

    // Registre de pipeline DI/EX
    reg  [7:0] OP_diex;
    reg  [3:0] Rd_diex;
    reg  [7:0] B_diex;
    reg  [7:0] C_diex;
    reg  [7:0] StoreData_diex;
    reg        WB_diex;
    reg        MEM_diex;
    reg  [2:0] ALUOp_diex;

    // Signaux combinatoires EX (ALU)
    wire [7:0] alu_A;
    wire [7:0] alu_B;
    wire [2:0] alu_Ctrl;
    wire [7:0] alu_S;
    wire       alu_C_flag;
    wire       alu_O_flag;
    wire       alu_N_flag;
    wire [7:0] ex_res;

    // Registre de pipeline EX/MEM
    reg  [7:0] OP_exmem;
    reg  [7:0] A_exmem;
    reg  [7:0] B_exmem;
    reg        WB_exmem;
    reg        MEM_exmem;
    reg  [3:0] Rd_exmem;

    // Signaux combinatoires MEM (MemData)
    wire [7:0] dm_ADDR;
    wire [7:0] dm_DATA_IN;
    wire       dm_RW;
    wire [7:0] dm_DATA_OUT;

    // Registre de pipeline MEM/WB
    reg  [7:0] OP_memwb;
    reg  [7:0] A_memwb;
    reg        WB_memwb;
    reg  [3:0] Rd_memwb;
    wire [7:0] wb_data;

    // Instanciations
    MemInstr Proc_MI (
        .MEM_ADR (pc_addr),
        .CLK     (proc_CLK),
        .MEM_OUT (out_INSTR_IM)
    );

    BancReg Proc_BR (
        .adr_A (rf_adr_A),
        .adr_B (rf_adr_B),
        .adr_W (Rd_memwb),
        .W     (WB_memwb),
        .data  (wb_data),
        .RST   (proc_RST),
        .CLK   (proc_CLK),
        .QA    (reg_QA),
        .QB    (reg_QB)
    );

    ALU Proc_ALU (
        .A        (alu_A),
        .B        (alu_B),
        .Ctrl_ALU (alu_Ctrl),
        .C        (alu_C_flag),
        .O        (alu_O_flag),
        .N        (alu_N_flag),
        .S        (alu_S)
    );

    MemData #(
        .ADDR_BITS(DATA_ADDR_BITS)
    ) Proc_MD (
        .MEM_ADR (dm_ADDR),
        .MEM_IN  (dm_DATA_IN),
        .RW      (dm_RW),
        .RST     (proc_RST),
        .CLK     (proc_CLK),
        .MEM_OUT (dm_DATA_OUT)
    );

    // Adresse suivante présentée à la ROM
    assign pc_addr = (!proc_RST) ? 8'h00 :
                     stall       ? PC    :
                                   (PC + 8'd1);

    // Décodage combinatoire (étage DI)
    always @(*) begin
        rf_adr_A    = 4'd0;
        rf_adr_B    = 4'd0;
        uses_A      = 1'b0;
        uses_B      = 1'b0;
        wb_lidi     = 1'b0;
        mem_rw_lidi = 1'b1;
        alu_op_lidi = ALU_NOP;

        case (OP_lidi)
            OP_ADD: begin
                rf_adr_A = B_lidi[3:0]; uses_A = 1'b1;
                rf_adr_B = C_lidi[3:0]; uses_B = 1'b1;
                wb_lidi  = 1'b1; alu_op_lidi = ALU_ADD;
            end
            OP_MUL: begin
                rf_adr_A = B_lidi[3:0]; uses_A = 1'b1;
                rf_adr_B = C_lidi[3:0]; uses_B = 1'b1;
                wb_lidi  = 1'b1; alu_op_lidi = ALU_MUL;
            end
            OP_SOU: begin
                rf_adr_A = B_lidi[3:0]; uses_A = 1'b1;
                rf_adr_B = C_lidi[3:0]; uses_B = 1'b1;
                wb_lidi  = 1'b1; alu_op_lidi = ALU_SUB;
            end
            OP_AND: begin
                rf_adr_A = B_lidi[3:0]; uses_A = 1'b1;
                rf_adr_B = C_lidi[3:0]; uses_B = 1'b1;
                wb_lidi  = 1'b1; alu_op_lidi = ALU_AND;
            end
            OP_OR: begin
                rf_adr_A = B_lidi[3:0]; uses_A = 1'b1;
                rf_adr_B = C_lidi[3:0]; uses_B = 1'b1;
                wb_lidi  = 1'b1; alu_op_lidi = ALU_OR;
            end
            OP_XOR: begin
                rf_adr_A = B_lidi[3:0]; uses_A = 1'b1;
                rf_adr_B = C_lidi[3:0]; uses_B = 1'b1;
                wb_lidi  = 1'b1; alu_op_lidi = ALU_XOR;
            end
            OP_NOT: begin
                rf_adr_A = B_lidi[3:0]; uses_A = 1'b1;
                wb_lidi  = 1'b1; alu_op_lidi = ALU_NOT;
            end
            OP_COP: begin
                rf_adr_A = B_lidi[3:0]; uses_A = 1'b1;
                wb_lidi  = 1'b1;
            end
            OP_AFC: begin
                wb_lidi = 1'b1;
            end
            OP_LOAD: begin
                wb_lidi = 1'b1;
            end
            OP_STORE: begin
                rf_adr_A    = B_lidi[3:0]; uses_A = 1'b1;
                mem_rw_lidi = 1'b0;
            end
            default: ;
        endcase
    end

    // Détection d'aléas RAW (le cas MEM/WB est géré par le bypass D->Q)
    always @(*) begin
        stall = 1'b0;
        if (WB_diex &&
            ((uses_A && (rf_adr_A == Rd_diex)) || (uses_B && (rf_adr_B == Rd_diex))))
            stall = 1'b1;
        if (WB_exmem &&
            ((uses_A && (rf_adr_A == Rd_exmem)) || (uses_B && (rf_adr_B == Rd_exmem))))
            stall = 1'b1;
    end

    // Chemins combinatoires EX, MEM et WB
    assign alu_A    = B_diex;
    assign alu_B    = C_diex;
    assign alu_Ctrl = ALUOp_diex;

    assign ex_res = (OP_diex == OP_AFC  || OP_diex == OP_COP ||
                     OP_diex == OP_LOAD || OP_diex == OP_STORE) ? B_diex : alu_S;

    assign dm_ADDR    = A_exmem;
    assign dm_DATA_IN = B_exmem;
    assign dm_RW      = MEM_exmem;

    assign wb_data = (OP_memwb == OP_LOAD) ? dm_DATA_OUT : A_memwb;

    // Registres de pipeline synchrones
    always @(posedge proc_CLK) begin
        if (!proc_RST) begin
            PC             <= 8'h00;

            OP_diex        <= OP_NOP;
            Rd_diex        <= 4'd0;
            B_diex         <= 8'h00;
            C_diex         <= 8'h00;
            StoreData_diex <= 8'h00;
            WB_diex        <= 1'b0;
            MEM_diex       <= 1'b1;
            ALUOp_diex     <= ALU_NOP;

            OP_exmem       <= OP_NOP;
            A_exmem        <= 8'h00;
            B_exmem        <= 8'h00;
            WB_exmem       <= 1'b0;
            MEM_exmem      <= 1'b1;
            Rd_exmem       <= 4'd0;

            OP_memwb       <= OP_NOP;
            A_memwb        <= 8'h00;
            WB_memwb       <= 1'b0;
            Rd_memwb       <= 4'd0;
        end else begin
            if (stall) begin
                PC             <= PC;
                OP_diex        <= OP_NOP;
                Rd_diex        <= 4'd0;
                B_diex         <= 8'h00;
                C_diex         <= 8'h00;
                StoreData_diex <= 8'h00;
                WB_diex        <= 1'b0;
                MEM_diex       <= 1'b1;
                ALUOp_diex     <= ALU_NOP;
            end else begin
                PC         <= pc_addr;
                OP_diex    <= OP_lidi;
                Rd_diex    <= A_lidi[3:0];
                WB_diex    <= wb_lidi;
                MEM_diex   <= mem_rw_lidi;
                ALUOp_diex <= alu_op_lidi;

                if (OP_lidi == OP_AFC || OP_lidi == OP_LOAD)
                    B_diex <= B_lidi;
                else if (OP_lidi == OP_STORE)
                    B_diex <= A_lidi;
                else
                    B_diex <= reg_QA;

                C_diex <= reg_QB;

                if (OP_lidi == OP_STORE)
                    StoreData_diex <= reg_QA;
                else
                    StoreData_diex <= 8'h00;
            end

            OP_exmem  <= OP_diex;
            A_exmem   <= ex_res;
            B_exmem   <= StoreData_diex;
            WB_exmem  <= WB_diex;
            MEM_exmem <= MEM_diex;
            Rd_exmem  <= Rd_diex;

            OP_memwb  <= OP_exmem;
            A_memwb   <= A_exmem;
            WB_memwb  <= WB_exmem;
            Rd_memwb  <= Rd_exmem;
        end
    end

    assign proc_QA   = reg_QA;
    assign proc_QB   = reg_QB;
    assign dbg_W     = WB_memwb;
    assign dbg_Rd    = Rd_memwb;
    assign dbg_data  = wb_data;
    assign dbg_stall = stall;

    wire _unused_alu = &{alu_C_flag, alu_O_flag, alu_N_flag, 1'b0};

endmodule

// =============================================================================
// 3) ALU (8 bits, flags C, O, N)
// =============================================================================
module ALU (
    input  wire [7:0] A,
    input  wire [7:0] B,
    input  wire [2:0] Ctrl_ALU,
    output wire       C,
    output wire       O,
    output wire       N,
    output wire [7:0] S
);
    reg [15:0] temp;

    always @(*) begin
        temp = 16'd0;
        case (Ctrl_ALU)
            3'b001:  temp[8:0] = {1'b0, A} + {1'b0, B};
            3'b010:  temp      = {8'd0, A} * {8'd0, B};
            3'b011:  temp[7:0] = A - B;
            3'b100:  temp[7:0] = A & B;
            3'b101:  temp[7:0] = A | B;
            3'b110:  temp[7:0] = A ^ B;
            3'b111:  temp[7:0] = ~A;
            default: temp      = 16'd0;
        endcase
    end

    assign N = (Ctrl_ALU == 3'b011) && (A < B);
    assign O = (Ctrl_ALU == 3'b010) && (temp[15:8] != 8'd0);
    assign C = (Ctrl_ALU == 3'b001) ? temp[8] : 1'b0;
    assign S = temp[7:0];

endmodule

// =============================================================================
// 4) Banc de registres (16 x 8 bits, reset synchrone actif bas, bypass D->Q)
// =============================================================================
module BancReg (
    input  wire [3:0] adr_A,
    input  wire [3:0] adr_B,
    input  wire [3:0] adr_W,
    input  wire       W,
    input  wire [7:0] data,
    input  wire       RST,
    input  wire       CLK,
    output wire [7:0] QA,
    output wire [7:0] QB
);
    reg [7:0] regs [0:15];
    integer i;

    always @(posedge CLK) begin
        if (!RST) begin
            for (i = 0; i < 16; i = i + 1)
                regs[i] <= 8'h00;
        end else if (W) begin
            regs[adr_W] <= data;
        end
    end

    assign QA = (W && (adr_A == adr_W)) ? data : regs[adr_A];
    assign QB = (W && (adr_B == adr_W)) ? data : regs[adr_B];

endmodule

// =============================================================================
// 5) Mémoire de données synchrone (RW=1 lecture, RW=0 écriture)
// =============================================================================
module MemData #(
    parameter ADDR_BITS = 4
) (
    input  wire [7:0] MEM_ADR,
    input  wire [7:0] MEM_IN,
    input  wire       RW,
    input  wire       RST,
    input  wire       CLK,
    output reg  [7:0] MEM_OUT
);
    localparam DEPTH = (1 << ADDR_BITS);
    reg [7:0] mem [0:DEPTH-1];
    wire [ADDR_BITS-1:0] idx = MEM_ADR[ADDR_BITS-1:0];
    integer i;

    always @(posedge CLK) begin
        if (!RST) begin
            for (i = 0; i < DEPTH; i = i + 1)
                mem[i] <= 8'h00;
            MEM_OUT <= 8'h00;
        end else if (!RW) begin
            mem[idx] <= MEM_IN;
        end else begin
            MEM_OUT <= mem[idx];
        end
    end

    wire _unused_mem_adr = &{MEM_ADR, 1'b0};

endmodule

// =============================================================================
// 6) Mémoire d'instructions ROM synchrone (format Tableau 1)
// =============================================================================
module MemInstr (
    input  wire [7:0]  MEM_ADR,
    input  wire        CLK,
    output reg  [31:0] MEM_OUT
);
    localparam [7:0] OP_ADD   = 8'h01;
    localparam [7:0] OP_MUL   = 8'h02;
    localparam [7:0] OP_SOU   = 8'h03;
    localparam [7:0] OP_COP   = 8'h05;
    localparam [7:0] OP_AFC   = 8'h06;
    localparam [7:0] OP_LOAD  = 8'h07;
    localparam [7:0] OP_STORE = 8'h08;
    localparam [7:0] OP_AND   = 8'h14;
    localparam [7:0] OP_OR    = 8'h15;
    localparam [7:0] OP_XOR   = 8'h16;
    localparam [7:0] OP_NOT   = 8'h17;

    always @(posedge CLK) begin
        case (MEM_ADR)
            8'd0:    MEM_OUT <= {OP_AFC,   8'h01, 8'h0A, 8'h00}; // AFC   R1, #10
            8'd1:    MEM_OUT <= {OP_AFC,   8'h02, 8'h05, 8'h00}; // AFC   R2, #5
            8'd2:    MEM_OUT <= {OP_ADD,   8'h03, 8'h01, 8'h02}; // ADD   R3, R1, R2  -> 15
            8'd3:    MEM_OUT <= {OP_MUL,   8'h04, 8'h01, 8'h02}; // MUL   R4, R1, R2  -> 50
            8'd4:    MEM_OUT <= {OP_SOU,   8'h05, 8'h01, 8'h02}; // SOU   R5, R1, R2  -> 5
            8'd5:    MEM_OUT <= {OP_COP,   8'h06, 8'h01, 8'h00}; // COP   R6, R1      -> 10
            8'd6:    MEM_OUT <= {OP_AND,   8'h07, 8'h01, 8'h02}; // AND   R7, R1, R2  -> 0
            8'd7:    MEM_OUT <= {OP_OR,    8'h08, 8'h01, 8'h02}; // OR    R8, R1, R2  -> 15
            8'd8:    MEM_OUT <= {OP_XOR,   8'h09, 8'h01, 8'h02}; // XOR   R9, R1, R2  -> 15
            8'd9:    MEM_OUT <= {OP_NOT,   8'h0A, 8'h01, 8'h00}; // NOT   R10, R1     -> 245 (0xF5)
            8'd10:   MEM_OUT <= {OP_STORE, 8'h0A, 8'h03, 8'h00}; // STORE @10, R3     -> Mem[10]=15
            8'd11:   MEM_OUT <= {OP_LOAD,  8'h0B, 8'h0A, 8'h00}; // LOAD  R11, @10    -> 15
            8'd12:   MEM_OUT <= {OP_AFC,   8'h0C, 8'h2A, 8'h00}; // AFC   R12, #42
            default: MEM_OUT <= 32'h0000_0000;                   // NOP
        endcase
    end

endmodule

`default_nettype wire
