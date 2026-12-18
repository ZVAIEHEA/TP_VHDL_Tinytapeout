# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

# Résultats attendus dans l'ordre des écritures (Rd, valeur 8 bits)
# Vérifie les 11 instructions (dont STORE @10, R3 suivi de LOAD R11, @10)
EXPECTED_WRITES = [
    (1, 10),   # AFC   R1, #10      (0x0A)
    (2, 5),    # AFC   R2, #5       (0x05)
    (3, 15),   # ADD   R3, R1, R2   (0x0F)
    (4, 50),   # MUL   R4, R1, R2   (0x32)
    (5, 5),    # SOU   R5, R1, R2   (0x05)
    (6, 10),   # COP   R6, R1       (0x0A)
    (7, 0),    # AND   R7, R1, R2   (0x00)
    (8, 15),   # OR    R8, R1, R2   (0x0F)
    (9, 15),   # XOR   R9, R1, R2   (0x0F)
    (10, 245), # NOT   R10, R1      (0xF5)
    (11, 15),  # LOAD  R11, @10     (0x0F)
    (12, 42),  # AFC   R12, #42     (0x2A)
]


@cocotb.test()
async def test_project(dut):
    dut._log.info("Start")

    # Horloge à 100 kHz (période = 10 us)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    # Reset synchrone actif à l'état bas
    dut._log.info("Reset")
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)

    # Relâchement du reset sur front descendant (évite tout conflit RTL / gate-level)
    await FallingEdge(dut.clk)
    assert int(dut.uio_out.value) == 0, "uio_out doit rester à 0"
    assert int(dut.uio_oe.value) == 0, "uio_oe doit rester à 0"
    assert int(dut.uo_out.value) == 0, "dbg_data doit valoir 0 en sortie de reset"
    dut.rst_n.value = 1

    dut._log.info("Test du processeur RISC (tt_um_risc_proc)")

    writes = []
    stall_cycles = 0

    # 22 cycles suffisent pour exécuter les 13 instructions + les 2 bulles + vider le pipeline
    for cycle in range(1, 23):
        await RisingEdge(dut.clk)
        # On échantillonne sur le front descendant (5 us après posedge : signaux stabilisés)
        await FallingEdge(dut.clk)

        # ui_in[1:0] = 2'b11 -> {2'b00, dbg_stall, dbg_W, dbg_Rd[3:0]}
        dut.ui_in.value = 3
        await Timer(500, unit="ns")
        status = int(dut.uo_out.value)
        assert (status & 0xC0) == 0, f"Cycle {cycle}: bits 7:6 de status inattendus ({status:#04x})"

        rd = status & 0x0F
        w_en = (status >> 4) & 0x01
        stall = (status >> 5) & 0x01

        # ui_in[1:0] = 2'b00 -> dbg_data
        dut.ui_in.value = 0
        await Timer(500, unit="ns")
        data = int(dut.uo_out.value)

        if stall:
            stall_cycles += 1
            dut._log.info(f"Cycle {cycle:02d}: STALL détecté")

        if w_en:
            writes.append((rd, data))
            dut._log.info(f"Cycle {cycle:02d}: WB R{rd} = {data} (0x{data:02X})")

            # Vérifie la lecture R1=10 et le bypass D->Q sur R2=5 quand ADD arrive en DI
            if rd == 2:
                dut.ui_in.value = 1
                await Timer(500, unit="ns")
                qa = int(dut.uo_out.value)
                assert qa == 10, f"proc_QA attendu = 10 (R1), obtenu = {qa}"

                dut.ui_in.value = 2
                await Timer(500, unit="ns")
                qb = int(dut.uo_out.value)
                assert qb == 5, f"proc_QB attendu = 5 (R2 via bypass), obtenu = {qb}"

                dut.ui_in.value = 0

    assert writes == EXPECTED_WRITES, (
        f"Écritures incorrectes !\n  Attendu : {EXPECTED_WRITES}\n  Obtenu  : {writes}"
    )
    assert stall_cycles == 2, f"Attendu 2 cycles de stall, obtenu {stall_cycles}"
    assert int(dut.uio_out.value) == 0, "uio_out doit rester à 0"
    assert int(dut.uio_oe.value) == 0, "uio_oe doit rester à 0"

    dut._log.info("SUCCES : R1..R12, Mem[10], bypass D->Q et 2 stalls validés !")
