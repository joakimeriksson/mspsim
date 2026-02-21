/**
 * Copyright (c) 2007, Swedish Institute of Computer Science.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the Institute nor the names of its contributors
 *    may be used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE INSTITUTE AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE INSTITUTE OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 * This file is part of MSPSim.
 *
 * -----------------------------------------------------------------
 *
 * PerformanceBenchmark
 *
 * Author  : Joakim Eriksson
 * Created : 2026
 */
package se.sics.mspsim.util;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

import se.sics.mspsim.config.MSP430f1611Config;
import se.sics.mspsim.config.MSP430f5437Config;
import se.sics.mspsim.core.MSP430;
import se.sics.mspsim.core.MSP430Config;
import se.sics.mspsim.core.MSP430Constants;

/**
 * Performance benchmarks for MSPSim emulation engine.
 *
 * Runs a suite of micro-benchmarks that exercise different aspects of the
 * emulation engine using raw MSP430 opcodes written directly to memory.
 * Also supports running firmware-based benchmarks with existing ELF files.
 *
 * Usage:
 *   java -cp mspsim.jar se.sics.mspsim.util.PerformanceBenchmark [options]
 *
 * Options:
 *   -warmup N      Number of warmup iterations (default: 3)
 *   -iterations N  Number of measured iterations (default: 5)
 *   -instructions N Instructions per iteration (default: 10000000)
 *   -firmware FILE Run firmware-based benchmark with given ELF file
 *   -only NAME     Run only the named benchmark
 *   -list          List available benchmarks
 */
public class PerformanceBenchmark {

    // MSP430f1611 memory layout
    private static final int RAM_START = 0x1100;
    private static final int FLASH_START = 0x4000;
    private static final int RESET_VECTOR = 0xfffe;

    // Default benchmark parameters
    private int warmupIterations = 3;
    private int measuredIterations = 5;
    private int instructionsPerIteration = 10_000_000;

    private final List<BenchmarkResult> results = new ArrayList<>();

    // ---------------------------------------------------------------
    // Benchmark result container
    // ---------------------------------------------------------------

    static class BenchmarkResult {
        final String name;
        final String description;
        final long instructions;
        final long emulatedCycles;
        final double[] wallTimeMs;
        final double medianMs;
        final double minMs;
        final double maxMs;
        final double mipsMedian;      // million instructions / sec
        final double mcyclesMedian;   // million emulated cycles / sec

        BenchmarkResult(String name, String description, long instructions,
                        long emulatedCycles, double[] wallTimeMs) {
            this.name = name;
            this.description = description;
            this.instructions = instructions;
            this.emulatedCycles = emulatedCycles;
            this.wallTimeMs = wallTimeMs;

            double[] sorted = wallTimeMs.clone();
            java.util.Arrays.sort(sorted);
            this.minMs = sorted[0];
            this.maxMs = sorted[sorted.length - 1];
            this.medianMs = sorted[sorted.length / 2];
            this.mipsMedian = (instructions / 1_000_000.0) / (medianMs / 1_000.0);
            this.mcyclesMedian = (emulatedCycles / 1_000_000.0) / (medianMs / 1_000.0);
        }
    }

    // ---------------------------------------------------------------
    // Helper: write a 16-bit word to memory (little-endian)
    // ---------------------------------------------------------------

    private static void writeWord(int[] memory, int address, int value) {
        memory[address] = value & 0xff;
        memory[address + 1] = (value >> 8) & 0xff;
    }

    // ---------------------------------------------------------------
    // Helper: create a fresh CPU and set reset vector
    // ---------------------------------------------------------------

    private static MSP430 createCPU(MSP430Config config) {
        return new MSP430(0, new ComponentRegistry(), config);
    }

    private static void setResetVector(int[] memory, int entryPoint, int maxInterrupt) {
        int resetAddr = 0xfffe - (maxInterrupt - maxInterrupt) * 2; // = 0xfffe
        writeWord(memory, resetAddr, entryPoint);
    }

    // ---------------------------------------------------------------
    // Benchmark 1: Register-only ALU loop
    //
    // Tight loop using only register operations (MOV, ADD, SUB, CMP).
    // This measures the pure instruction decode + execute overhead with
    // no memory operands.
    //
    // Code:
    //   MOV #0, R4        ; counter = 0
    //   MOV #N, R5        ; limit
    // loop:
    //   ADD #1, R4        ; counter++
    //   ADD R4, R6        ; accumulate
    //   SUB #1, R5        ; limit--
    //   CMP #0, R5        ; check zero (uses CG)
    //   JNE loop          ; branch back
    //   JMP $             ; halt (spin)
    // ---------------------------------------------------------------

    private void benchRegisterALU() {
        String name = "register-alu";
        String desc = "Register-only ADD/SUB/CMP loop (no memory operands)";

        // We want the inner loop to execute instructionsPerIteration times.
        // The loop body is 4 instructions + 1 jump = 5 instructions per iteration.
        // We set R5 = instructionsPerIteration / 5 to get roughly the right count.
        int loopCount = instructionsPerIteration / 5;

        MSP430Config config = new MSP430f1611Config();
        double[] times = new double[measuredIterations];
        long emulatedCycles = 0;
        long totalInstructions = 0;

        for (int iter = -warmupIterations; iter < measuredIterations; iter++) {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;

            int pc = FLASH_START;
            // MOV #0, R4  => MOV using CG2 (R3, As=00 => constant 0): 0x4304
            writeWord(mem, pc, 0x4304); pc += 2;

            // MOV #loopCount, R5 => MOV #imm, R5: opcode 0x4035, followed by immediate
            writeWord(mem, pc, 0x4035); pc += 2;
            writeWord(mem, pc, loopCount & 0xffff); pc += 2;

            int loopStart = pc;

            // ADD #1, R4 => ADD using CG2 (R3, As=01 => constant 1): 0x5314
            writeWord(mem, pc, 0x5314); pc += 2;

            // ADD R4, R6 => ADD Rs=R4, Rd=R6: 0x5406
            writeWord(mem, pc, 0x5406); pc += 2;

            // SUB #1, R5 => SUB using CG2 (R3, As=01 => constant 1): 0x8315
            writeWord(mem, pc, 0x8315); pc += 2;

            // JNE loop  => 0x2000 | (offset as 10-bit signed word offset)
            // offset = (loopStart - (pc + 2)) / 2
            int offset = (loopStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2;

            // JMP $ (spin: offset = -1 => 0x3fff)
            writeWord(mem, pc, 0x3fff); pc += 2;

            // Set reset vector
            setResetVector(mem, FLASH_START, config.maxInterruptVector);
            cpu.reset();

            // Count: 2 setup instructions + loopCount * (3 ALU + 1 JNE) + 1 final JNE-not-taken
            // We step enough to cover the loop
            long instCount = 2 + (long) loopCount * 4 + 1;

            long startCycles = cpu.cycles;
            long startNs = System.nanoTime();
            cpu.stepInstructions((int) instCount);
            long elapsedNs = System.nanoTime() - startNs;
            emulatedCycles = cpu.cycles - startCycles;
            totalInstructions = instCount;

            if (iter >= 0) {
                times[iter] = elapsedNs / 1_000_000.0;
            }
        }

        results.add(new BenchmarkResult(name, desc, totalInstructions, emulatedCycles, times));
    }

    // ---------------------------------------------------------------
    // Benchmark 2: Memory load/store loop
    //
    // Loop that reads and writes to RAM using fixed offsets from a
    // base register, testing memory subsystem overhead.
    //
    // Code:
    //   MOV #RAM_START, R4   ; base pointer (fixed)
    //   MOV #N, R6           ; counter
    // loop:
    //   MOV 0(R4), R7        ; load word from RAM (indexed)
    //   ADD 2(R4), R7        ; load + add from RAM
    //   MOV R7, 4(R4)        ; store word to RAM (indexed)
    //   SUB #1, R6           ; counter--
    //   JNE loop
    //   JMP $
    // ---------------------------------------------------------------

    private void benchMemoryLoadStore() {
        String name = "memory-load-store";
        String desc = "Memory load/store with indexed addressing from fixed base";

        int loopCount = instructionsPerIteration / 5;

        MSP430Config config = new MSP430f1611Config();
        double[] times = new double[measuredIterations];
        long emulatedCycles = 0;
        long totalInstructions = 0;

        for (int iter = -warmupIterations; iter < measuredIterations; iter++) {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;

            // Initialize some data in RAM at RAM_START
            for (int i = 0; i < 256; i++) {
                writeWord(mem, RAM_START + i * 2, i * 3 + 7);
            }

            int pc = FLASH_START;

            // MOV #RAM_START, R4
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, RAM_START); pc += 2;

            // MOV #loopCount, R6
            writeWord(mem, pc, 0x4036); pc += 2;
            writeWord(mem, pc, loopCount & 0xffff); pc += 2;

            int loopStart = pc;

            // MOV 0(R4), R7 => MOV indexed (As=01, src=R4), dst=R7
            // 0x4417
            writeWord(mem, pc, 0x4417); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2;

            // ADD 2(R4), R7 => ADD indexed (As=01, src=R4), dst=R7
            // 0x5417
            writeWord(mem, pc, 0x5417); pc += 2;
            writeWord(mem, pc, 0x0002); pc += 2;

            // MOV R7, 4(R4) => MOV src=R7 (As=00), dst=R4 indexed (Ad=1)
            // 0x4784
            writeWord(mem, pc, 0x4784); pc += 2;
            writeWord(mem, pc, 0x0004); pc += 2;

            // SUB #1, R6 => 0x8316 (CG2 As=01 => 1)
            writeWord(mem, pc, 0x8316); pc += 2;

            // JNE loop
            int offset = (loopStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2;

            // JMP $
            writeWord(mem, pc, 0x3fff); pc += 2;

            setResetVector(mem, FLASH_START, config.maxInterruptVector);
            cpu.reset();

            long instCount = 2 + (long) loopCount * 5 + 1;
            long startCycles = cpu.cycles;
            long startNs = System.nanoTime();
            cpu.stepInstructions((int) instCount);
            long elapsedNs = System.nanoTime() - startNs;
            emulatedCycles = cpu.cycles - startCycles;
            totalInstructions = instCount;

            if (iter >= 0) {
                times[iter] = elapsedNs / 1_000_000.0;
            }
        }

        results.add(new BenchmarkResult(name, desc, totalInstructions, emulatedCycles, times));
    }

    // ---------------------------------------------------------------
    // Benchmark 3: Branch-heavy workload
    //
    // Exercises the jump/branch path with many taken and not-taken branches.
    // Simulates a simple bubble-sort-like comparison pattern.
    //
    // Code:
    //   MOV #N, R6          ; outer counter
    // outer:
    //   MOV #5, R4           ; inner counter
    //   MOV #0x1234, R7      ; value A
    //   MOV #0x5678, R8      ; value B
    // inner:
    //   CMP R7, R8           ; compare
    //   JGE skip             ; skip swap if R8 >= R7
    //   MOV R8, R9           ; swap via R9
    //   MOV R7, R8
    //   MOV R9, R7
    // skip:
    //   SUB #1, R4
    //   JNE inner
    //   SUB #1, R6
    //   JNE outer
    //   JMP $
    // ---------------------------------------------------------------

    private void benchBranchHeavy() {
        String name = "branch-heavy";
        String desc = "Branch-heavy CMP/JGE/JNE pattern (simulates comparisons)";

        // Inner loop = 5 iterations of ~5 instructions = 25 instructions per outer
        // Plus 4 outer overhead = 29 per outer iteration
        int outerCount = instructionsPerIteration / 29;

        MSP430Config config = new MSP430f1611Config();
        double[] times = new double[measuredIterations];
        long emulatedCycles = 0;
        long totalInstructions = 0;

        for (int iter = -warmupIterations; iter < measuredIterations; iter++) {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;

            int pc = FLASH_START;

            // MOV #outerCount, R6
            writeWord(mem, pc, 0x4036); pc += 2;
            writeWord(mem, pc, outerCount & 0xffff); pc += 2;

            int outerStart = pc;

            // MOV #5, R4  (inner count)
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 5); pc += 2;

            // MOV #0x1234, R7
            writeWord(mem, pc, 0x4037); pc += 2;
            writeWord(mem, pc, 0x1234); pc += 2;

            // MOV #0x5678, R8
            writeWord(mem, pc, 0x4038); pc += 2;
            writeWord(mem, pc, 0x5678); pc += 2;

            int innerStart = pc;

            // CMP R7, R8 => 0x9708
            writeWord(mem, pc, 0x9708); pc += 2;

            // JGE skip => skip over 3 MOV instructions = skip 6 bytes = offset +3
            writeWord(mem, pc, 0x3403); pc += 2;

            // MOV R8, R9 => 0x4809
            writeWord(mem, pc, 0x4809); pc += 2;
            // MOV R7, R8 => 0x4708
            writeWord(mem, pc, 0x4708); pc += 2;
            // MOV R9, R7 => 0x4907
            writeWord(mem, pc, 0x4907); pc += 2;

            // skip:
            // SUB #1, R4
            writeWord(mem, pc, 0x8314); pc += 2;
            // JNE inner
            int offset = (innerStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2;

            // SUB #1, R6
            writeWord(mem, pc, 0x8316); pc += 2;
            // JNE outer
            offset = (outerStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2;

            // JMP $
            writeWord(mem, pc, 0x3fff); pc += 2;

            setResetVector(mem, FLASH_START, config.maxInterruptVector);
            cpu.reset();

            // Estimate: 1 setup + outerCount * (3 setup + 5 * (CMP + JGE + SUB + JNE) + SUB + JNE)
            // R8 (0x5678) >= R7 (0x1234), so JGE is always taken, swap never executes
            // Inner: 5 * 4 = 20, outer overhead: 3 + 2 = 5, so 25 per outer
            long instCount = 1 + (long) outerCount * (3 + 5 * 4 + 2) + 1;

            long startCycles = cpu.cycles;
            long startNs = System.nanoTime();
            cpu.stepInstructions((int) instCount);
            long elapsedNs = System.nanoTime() - startNs;
            emulatedCycles = cpu.cycles - startCycles;
            totalInstructions = instCount;

            if (iter >= 0) {
                times[iter] = elapsedNs / 1_000_000.0;
            }
        }

        results.add(new BenchmarkResult(name, desc, totalInstructions, emulatedCycles, times));
    }

    // ---------------------------------------------------------------
    // Benchmark 4: CALL/RET function call overhead
    //
    // Measures the cost of CALL and RET (PUSH PC, POP PC + memory ops).
    //
    // Code:
    //   MOV #STACK_TOP, SP
    //   MOV #N, R6
    // loop:
    //   CALL #func
    //   SUB #1, R6
    //   JNE loop
    //   JMP $
    // func:
    //   ADD #1, R4
    //   RET              ; MOV @SP+, PC = 0x4130
    // ---------------------------------------------------------------

    private void benchCallReturn() {
        String name = "call-return";
        String desc = "CALL/RET function call overhead (stack push/pop)";

        int loopCount = instructionsPerIteration / 5;
        int stackTop = RAM_START + 0x1000; // Plenty of stack space

        MSP430Config config = new MSP430f1611Config();
        double[] times = new double[measuredIterations];
        long emulatedCycles = 0;
        long totalInstructions = 0;

        for (int iter = -warmupIterations; iter < measuredIterations; iter++) {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;

            int pc = FLASH_START;

            // MOV #stackTop, SP => MOV #imm, R1
            writeWord(mem, pc, 0x4031); pc += 2;
            writeWord(mem, pc, stackTop); pc += 2;

            // MOV #loopCount, R6
            writeWord(mem, pc, 0x4036); pc += 2;
            writeWord(mem, pc, loopCount & 0xffff); pc += 2;

            int loopStart = pc;

            // CALL #func => 0x12b0 followed by address
            int funcAddr = FLASH_START + 0x100; // place function at known offset
            writeWord(mem, pc, 0x12b0); pc += 2;
            writeWord(mem, pc, funcAddr); pc += 2;

            // SUB #1, R6
            writeWord(mem, pc, 0x8316); pc += 2;

            // JNE loop
            int offset = (loopStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2;

            // JMP $
            writeWord(mem, pc, 0x3fff); pc += 2;

            // func: at funcAddr
            pc = funcAddr;
            // ADD #1, R4
            writeWord(mem, pc, 0x5314); pc += 2;
            // RET = MOV @SP+, PC = 0x4130
            writeWord(mem, pc, 0x4130); pc += 2;

            setResetVector(mem, FLASH_START, config.maxInterruptVector);
            cpu.reset();

            // 2 setup + loopCount * (CALL + ADD + RET + SUB + JNE) + 1 final
            long instCount = 2 + (long) loopCount * 5 + 1;

            long startCycles = cpu.cycles;
            long startNs = System.nanoTime();
            cpu.stepInstructions((int) instCount);
            long elapsedNs = System.nanoTime() - startNs;
            emulatedCycles = cpu.cycles - startCycles;
            totalInstructions = instCount;

            if (iter >= 0) {
                times[iter] = elapsedNs / 1_000_000.0;
            }
        }

        results.add(new BenchmarkResult(name, desc, totalInstructions, emulatedCycles, times));
    }

    // ---------------------------------------------------------------
    // Benchmark 5: Byte-mode operations
    //
    // Tests byte-mode (.B) instruction handling which uses different
    // masks and operand sizes.
    //
    // Code:
    //   MOV #N, R6
    //   MOV.B #0xAA, R4
    // loop:
    //   XOR.B #0xFF, R4    ; toggle all bits
    //   ADD.B #1, R4       ; increment (wraps at 0xFF)
    //   AND.B #0x0F, R5    ; mask low nibble of R5
    //   BIS.B R4, R5       ; OR into R5
    //   SUB #1, R6
    //   JNE loop
    //   JMP $
    // ---------------------------------------------------------------

    private void benchByteMode() {
        String name = "byte-mode";
        String desc = "Byte-mode (.B) ALU operations (XOR.B, ADD.B, AND.B, BIS.B)";

        int loopCount = instructionsPerIteration / 6;

        MSP430Config config = new MSP430f1611Config();
        double[] times = new double[measuredIterations];
        long emulatedCycles = 0;
        long totalInstructions = 0;

        for (int iter = -warmupIterations; iter < measuredIterations; iter++) {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;

            int pc = FLASH_START;

            // MOV #loopCount, R6
            writeWord(mem, pc, 0x4036); pc += 2;
            writeWord(mem, pc, loopCount & 0xffff); pc += 2;

            // MOV.B #0xAA, R4 => 0x4074, 0x00AA
            writeWord(mem, pc, 0x4074); pc += 2;
            writeWord(mem, pc, 0x00AA); pc += 2;

            int loopStart = pc;

            // XOR.B #0xFF, R4 => XOR=0xe, byte=1, src=#imm (R0, As=11), dst=R4
            // 0xe0 | (0x40) | 0x30 | 0x04 = 0xe474
            // Encoding: opcode(4) | src_reg(4) | Ad(1) | BW(1) | As(2) | dst_reg(4)
            // XOR.B #imm, R4: 0xe074, followed by 0x00FF
            // Actually: XOR = 0xe000 base for src=R0 (PC)
            // XOR.B #imm, R4 = 0xe070 | 0x0004 | BW=0x0040 | As=11=0x0030
            // = 0xe000 | 0x0000 (src=R0) | 0x0040 (BW) | 0x0030 (As=11) | 0x0004 (dst)
            // = 0xe074
            writeWord(mem, pc, 0xe074); pc += 2;
            writeWord(mem, pc, 0x00FF); pc += 2;

            // ADD.B #1, R4 => ADD using CG2: 0x5354
            // ADD = 0x5000, CG2 (R3) = 0x0300, As=01 = 0x0010, BW=1 = 0x0040, dst=R4 = 0x04
            // = 0x5000 | 0x0300 | 0x0040 | 0x0010 | 0x0004 = 0x5354
            writeWord(mem, pc, 0x5354); pc += 2;

            // AND.B #0x0F, R5 => 0xf075, 0x000F
            // AND = 0xf000, src=R0 (PC for #imm), BW=1 (0x40), As=11 (0x30), dst=R5
            writeWord(mem, pc, 0xf075); pc += 2;
            writeWord(mem, pc, 0x000F); pc += 2;

            // BIS.B R4, R5 => BIS = 0xd000, src=R4=0x0400, BW=1=0x0040, As=00, dst=R5=0x05
            // = 0xd445
            writeWord(mem, pc, 0xd445); pc += 2;

            // SUB #1, R6 (word mode)
            writeWord(mem, pc, 0x8316); pc += 2;

            // JNE loop
            int offset = (loopStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2;

            // JMP $
            writeWord(mem, pc, 0x3fff); pc += 2;

            setResetVector(mem, FLASH_START, config.maxInterruptVector);
            cpu.reset();

            long instCount = 2 + (long) loopCount * 6 + 1;

            long startCycles = cpu.cycles;
            long startNs = System.nanoTime();
            cpu.stepInstructions((int) instCount);
            long elapsedNs = System.nanoTime() - startNs;
            emulatedCycles = cpu.cycles - startCycles;
            totalInstructions = instCount;

            if (iter >= 0) {
                times[iter] = elapsedNs / 1_000_000.0;
            }
        }

        results.add(new BenchmarkResult(name, desc, totalInstructions, emulatedCycles, times));
    }

    // ---------------------------------------------------------------
    // Benchmark 6: Indexed addressing mode (memory-intensive)
    //
    // Uses X(Rn) addressing for both source and destination,
    // which involves additional memory reads for the index word.
    //
    // Code:
    //   MOV #RAM_START, R4   ; base
    //   MOV #N, R6           ; counter
    // loop:
    //   MOV 0(R4), R7        ; indexed read
    //   ADD 2(R4), R7        ; indexed read + add
    //   MOV R7, 4(R4)        ; indexed write
    //   SUB #1, R6
    //   JNE loop
    //   JMP $
    // ---------------------------------------------------------------

    private void benchIndexedAddressing() {
        String name = "indexed-addressing";
        String desc = "Indexed X(Rn) addressing mode for reads and writes";

        int loopCount = instructionsPerIteration / 5;

        MSP430Config config = new MSP430f1611Config();
        double[] times = new double[measuredIterations];
        long emulatedCycles = 0;
        long totalInstructions = 0;

        for (int iter = -warmupIterations; iter < measuredIterations; iter++) {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;

            // Init RAM
            for (int i = 0; i < 256; i++) {
                writeWord(mem, RAM_START + i * 2, i);
            }

            int pc = FLASH_START;

            // MOV #RAM_START, R4
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, RAM_START); pc += 2;

            // MOV #loopCount, R6
            writeWord(mem, pc, 0x4036); pc += 2;
            writeWord(mem, pc, loopCount & 0xffff); pc += 2;

            int loopStart = pc;

            // MOV 0(R4), R7 => MOV indexed src (As=01, src=R4), dst=R7
            // 0x4000 | 0x0400(src=R4) | 0x0010(As=01) | 0x0007(dst=R7) = 0x4417
            writeWord(mem, pc, 0x4417); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2; // index = 0

            // ADD 2(R4), R7 => ADD indexed src
            // 0x5000 | 0x0400 | 0x0010 | 0x0007 = 0x5417
            writeWord(mem, pc, 0x5417); pc += 2;
            writeWord(mem, pc, 0x0002); pc += 2; // index = 2

            // MOV R7, 4(R4) => MOV src=R7 (As=00), dst=R4 indexed (Ad=1)
            // 0x4000 | 0x0700(src=R7) | 0x0080(Ad=1) | 0x0004(dst=R4) = 0x4784
            writeWord(mem, pc, 0x4784); pc += 2;
            writeWord(mem, pc, 0x0004); pc += 2; // index = 4

            // SUB #1, R6
            writeWord(mem, pc, 0x8316); pc += 2;

            // JNE loop
            int offset = (loopStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2;

            // JMP $
            writeWord(mem, pc, 0x3fff); pc += 2;

            setResetVector(mem, FLASH_START, config.maxInterruptVector);
            cpu.reset();

            long instCount = 2 + (long) loopCount * 5 + 1;

            long startCycles = cpu.cycles;
            long startNs = System.nanoTime();
            cpu.stepInstructions((int) instCount);
            long elapsedNs = System.nanoTime() - startNs;
            emulatedCycles = cpu.cycles - startCycles;
            totalInstructions = instCount;

            if (iter >= 0) {
                times[iter] = elapsedNs / 1_000_000.0;
            }
        }

        results.add(new BenchmarkResult(name, desc, totalInstructions, emulatedCycles, times));
    }

    // ---------------------------------------------------------------
    // Benchmark 7: MSP430X extended instructions (20-bit)
    //
    // Tests the MSP430X extension word path with 20-bit operations.
    //
    // Code (with extension words):
    //   MOVA #N, R6          ; 20-bit immediate move
    // loop:
    //   ADDA #1, R4          ; 20-bit add
    //   SUBA #1, R6          ; 20-bit sub
    //   CMPA #0, R6          ; compare with 0
    //   JNE loop
    //   JMP $
    // ---------------------------------------------------------------

    private void benchMSP430X() {
        String name = "msp430x-extended";
        String desc = "MSP430X 20-bit MOVA/ADDA/SUBA instructions";

        int loopCount = instructionsPerIteration / 4;

        MSP430Config config = new MSP430f5437Config();
        double[] times = new double[measuredIterations];
        long emulatedCycles = 0;
        long totalInstructions = 0;

        for (int iter = -warmupIterations; iter < measuredIterations; iter++) {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;

            // MSP430f5437 has flash starting at 0x5c00
            int entryPoint = 0x5c00;
            int pc = entryPoint;

            // MOVA #loopCount, R6 => 0x0080 | (src_hi << 8) | dst_reg
            // MOVA_IMM2REG = 0x0080, format: 0x0080 | ((imm>>16)<<8) | Rdst, followed by imm_lo
            writeWord(mem, pc, 0x0086); pc += 2;   // MOVA #imm, R6 (high nibble = 0)
            writeWord(mem, pc, loopCount & 0xffff); pc += 2;

            int loopStart = pc;

            // ADDA #1, R4 => ADDA_IMM = 0x00a0 | Rdst
            // 0x00a4, followed by immediate
            writeWord(mem, pc, 0x00a4); pc += 2;
            writeWord(mem, pc, 0x0001); pc += 2;

            // SUBA #1, R6 => SUBA_IMM = 0x00b0 | Rdst
            writeWord(mem, pc, 0x00b6); pc += 2;
            writeWord(mem, pc, 0x0001); pc += 2;

            // CMPA #0, R6 => CMPA_IMM = 0x0090 | Rdst
            writeWord(mem, pc, 0x0096); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2;

            // JNE loop
            int offset = (loopStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2;

            // JMP $
            writeWord(mem, pc, 0x3fff); pc += 2;

            // Set reset vector for MSP430f5437 (maxInterruptVector = 63)
            writeWord(mem, 0xfffe, entryPoint);
            cpu.reset();

            long instCount = 1 + (long) loopCount * 4 + 1;

            long startCycles = cpu.cycles;
            long startNs = System.nanoTime();
            cpu.stepInstructions((int) instCount);
            long elapsedNs = System.nanoTime() - startNs;
            emulatedCycles = cpu.cycles - startCycles;
            totalInstructions = instCount;

            if (iter >= 0) {
                times[iter] = elapsedNs / 1_000_000.0;
            }
        }

        results.add(new BenchmarkResult(name, desc, totalInstructions, emulatedCycles, times));
    }

    // ---------------------------------------------------------------
    // Benchmark 8: Firmware-based benchmark
    //
    // Loads and runs an actual firmware ELF file for a fixed number
    // of instructions. This provides a realistic workload.
    // ---------------------------------------------------------------

    private void benchFirmware(String firmwarePath) {
        String name = "firmware:" + firmwarePath.substring(
                Math.max(firmwarePath.lastIndexOf('/'), firmwarePath.lastIndexOf('\\')) + 1);
        String desc = "Firmware execution: " + firmwarePath;

        MSP430Config config = new MSP430f1611Config();
        double[] times = new double[measuredIterations];
        long emulatedCycles = 0;
        long totalInstructions = instructionsPerIteration;

        for (int iter = -warmupIterations; iter < measuredIterations; iter++) {
            MSP430 cpu = createCPU(config);

            try {
                ELF elf = ELF.readELF(firmwarePath);
                elf.loadPrograms(cpu.memory);
                cpu.reset();
            } catch (IOException e) {
                System.err.println("Error loading firmware: " + e.getMessage());
                return;
            }

            long startCycles = cpu.cycles;
            long startNs = System.nanoTime();
            cpu.stepInstructions(instructionsPerIteration);
            long elapsedNs = System.nanoTime() - startNs;
            emulatedCycles = cpu.cycles - startCycles;

            if (iter >= 0) {
                times[iter] = elapsedNs / 1_000_000.0;
            }
        }

        results.add(new BenchmarkResult(name, desc, totalInstructions, emulatedCycles, times));
    }

    // ---------------------------------------------------------------
    // Run all benchmarks and print results
    // ---------------------------------------------------------------

    private void runAll(String firmwarePath, String onlyBenchmark) {
        System.out.println("=== MSPSim Performance Benchmark Suite ===");
        System.out.println("Warmup iterations:  " + warmupIterations);
        System.out.println("Measured iterations: " + measuredIterations);
        System.out.println("Instructions/iter:   " + instructionsPerIteration);
        System.out.println("Java version:        " + System.getProperty("java.version"));
        System.out.println("Java VM:             " + System.getProperty("java.vm.name")
                + " " + System.getProperty("java.vm.version"));
        System.out.println("OS:                  " + System.getProperty("os.name")
                + " " + System.getProperty("os.arch"));
        System.out.println();

        boolean runAll = (onlyBenchmark == null);

        if (runAll || "register-alu".equals(onlyBenchmark)) {
            System.out.print("Running register-alu... ");
            System.out.flush();
            benchRegisterALU();
            System.out.println("done.");
        }

        if (runAll || "memory-load-store".equals(onlyBenchmark)) {
            System.out.print("Running memory-load-store... ");
            System.out.flush();
            benchMemoryLoadStore();
            System.out.println("done.");
        }

        if (runAll || "branch-heavy".equals(onlyBenchmark)) {
            System.out.print("Running branch-heavy... ");
            System.out.flush();
            benchBranchHeavy();
            System.out.println("done.");
        }

        if (runAll || "call-return".equals(onlyBenchmark)) {
            System.out.print("Running call-return... ");
            System.out.flush();
            benchCallReturn();
            System.out.println("done.");
        }

        if (runAll || "byte-mode".equals(onlyBenchmark)) {
            System.out.print("Running byte-mode... ");
            System.out.flush();
            benchByteMode();
            System.out.println("done.");
        }

        if (runAll || "indexed-addressing".equals(onlyBenchmark)) {
            System.out.print("Running indexed-addressing... ");
            System.out.flush();
            benchIndexedAddressing();
            System.out.println("done.");
        }

        if (runAll || "msp430x-extended".equals(onlyBenchmark)) {
            System.out.print("Running msp430x-extended... ");
            System.out.flush();
            benchMSP430X();
            System.out.println("done.");
        }

        // Firmware-based benchmarks
        if (runAll || onlyBenchmark != null && onlyBenchmark.startsWith("firmware")) {
            String[] defaultFirmwares = {
                "firmware/sky/cputest.sky",
                "firmware/sky/timertest.sky",
                "firmware/sky/blink.sky",
                "firmware/sky/energest-demo.sky",
            };
            for (String fw : defaultFirmwares) {
                java.io.File f = new java.io.File(fw);
                if (f.exists()) {
                    String shortName = f.getName();
                    if (onlyBenchmark == null || onlyBenchmark.equals("firmware")
                            || onlyBenchmark.equals("firmware:" + shortName)) {
                        System.out.print("Running firmware:" + shortName + "... ");
                        System.out.flush();
                        benchFirmware(fw);
                        System.out.println("done.");
                    }
                }
            }
        }
        if (firmwarePath != null) {
            System.out.print("Running firmware:" + firmwarePath + "... ");
            System.out.flush();
            benchFirmware(firmwarePath);
            System.out.println("done.");
        }

        System.out.println();
        printResults();
    }

    private void printResults() {
        System.out.println("=== Results ===");
        System.out.println();
        System.out.printf("%-25s %10s %10s %10s %10s %10s %12s%n",
                "Benchmark", "Median ms", "Min ms", "Max ms",
                "MIPS", "Mcycles/s", "Instructions");
        System.out.printf("%-25s %10s %10s %10s %10s %10s %12s%n",
                "-".repeat(25), "-".repeat(10), "-".repeat(10), "-".repeat(10),
                "-".repeat(10), "-".repeat(10), "-".repeat(12));

        for (BenchmarkResult r : results) {
            System.out.printf("%-25s %10.1f %10.1f %10.1f %10.1f %10.1f %12d%n",
                    r.name, r.medianMs, r.minMs, r.maxMs,
                    r.mipsMedian, r.mcyclesMedian, r.instructions);
        }

        System.out.println();

        // Print detailed per-iteration data
        System.out.println("=== Detailed Per-Iteration Timings (ms) ===");
        System.out.println();
        for (BenchmarkResult r : results) {
            System.out.printf("%-25s:", r.name);
            for (double t : r.wallTimeMs) {
                System.out.printf(" %8.1f", t);
            }
            System.out.println();
        }

        System.out.println();

        // Print machine-readable summary for scripted comparison
        System.out.println("=== Machine-Readable Summary (CSV) ===");
        System.out.println("benchmark,median_ms,min_ms,max_ms,mips,mcycles_s,instructions,emulated_cycles");
        for (BenchmarkResult r : results) {
            System.out.printf("%s,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d%n",
                    r.name, r.medianMs, r.minMs, r.maxMs,
                    r.mipsMedian, r.mcyclesMedian, r.instructions, r.emulatedCycles);
        }
    }

    private static void listBenchmarks() {
        System.out.println("Available benchmarks:");
        System.out.println("  register-alu        - Register-only ALU operations (fastest path)");
        System.out.println("  memory-load-store   - Memory load/store with auto-increment");
        System.out.println("  branch-heavy        - Branch-heavy comparison pattern");
        System.out.println("  call-return         - CALL/RET function call overhead");
        System.out.println("  byte-mode           - Byte-mode (.B) operations");
        System.out.println("  indexed-addressing  - Indexed X(Rn) addressing mode");
        System.out.println("  msp430x-extended    - MSP430X 20-bit extended instructions");
    }

    // ---------------------------------------------------------------
    // Main entry point
    // ---------------------------------------------------------------

    public static void main(String[] args) {
        PerformanceBenchmark bench = new PerformanceBenchmark();
        String firmwarePath = null;
        String onlyBenchmark = null;

        for (int i = 0; i < args.length; i++) {
            switch (args[i]) {
                case "-warmup":
                    bench.warmupIterations = Integer.parseInt(args[++i]);
                    break;
                case "-iterations":
                    bench.measuredIterations = Integer.parseInt(args[++i]);
                    break;
                case "-instructions":
                    bench.instructionsPerIteration = Integer.parseInt(args[++i]);
                    break;
                case "-firmware":
                    firmwarePath = args[++i];
                    break;
                case "-only":
                    onlyBenchmark = args[++i];
                    break;
                case "-list":
                    listBenchmarks();
                    return;
                case "-help":
                case "--help":
                    System.out.println("Usage: PerformanceBenchmark [options]");
                    System.out.println("  -warmup N        Warmup iterations (default: 3)");
                    System.out.println("  -iterations N    Measured iterations (default: 5)");
                    System.out.println("  -instructions N  Instructions per iteration (default: 10000000)");
                    System.out.println("  -firmware FILE   Also run firmware-based benchmark");
                    System.out.println("  -only NAME       Run only named benchmark");
                    System.out.println("  -list            List available benchmarks");
                    return;
                default:
                    System.err.println("Unknown option: " + args[i]);
                    System.exit(1);
            }
        }

        bench.runAll(firmwarePath, onlyBenchmark);
    }
}
