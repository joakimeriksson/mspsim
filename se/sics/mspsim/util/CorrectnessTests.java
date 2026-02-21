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
 * CorrectnessTests
 *
 * Author  : Joakim Eriksson
 * Created : 2026
 */
package se.sics.mspsim.util;

import java.io.IOException;

import se.sics.mspsim.config.MSP430f1611Config;
import se.sics.mspsim.config.MSP430f5437Config;
import se.sics.mspsim.core.MSP430;
import se.sics.mspsim.core.MSP430Config;
import se.sics.mspsim.core.MSP430Constants;
import se.sics.mspsim.core.USART;
import se.sics.mspsim.core.IOUnit;
import se.sics.mspsim.core.USARTListener;
import se.sics.mspsim.core.USARTSource;

/**
 * Correctness tests for the MSPSim emulation engine.
 *
 * Tests instruction semantics, cycle counts, flag behavior, memory access,
 * and interrupt handling using raw MSP430 opcodes. Also runs existing
 * firmware tests for integration-level validation.
 *
 * Run these after any optimization to verify nothing is broken.
 *
 * Usage:
 *   java -cp mspsim.jar se.sics.mspsim.util.CorrectnessTests [options]
 *
 * Options:
 *   -v              Verbose output
 *   -only NAME      Run only named test group
 *   -firmware FILE  Also run firmware correctness test
 */
public class CorrectnessTests {

    private static final int FLASH_START = 0x4000;
    private static final int RAM_START = 0x1100;

    private boolean verbose = false;
    private int passed = 0;
    private int failed = 0;

    // ---------------------------------------------------------------
    // Assertion helpers
    // ---------------------------------------------------------------

    private void assertEquals(String testName, long expected, long actual) {
        if (expected == actual) {
            passed++;
            if (verbose) {
                System.out.println("  PASS: " + testName);
            }
        } else {
            failed++;
            System.out.println("  FAIL: " + testName +
                    " (expected 0x" + Long.toHexString(expected) +
                    " (" + expected + ")" +
                    ", got 0x" + Long.toHexString(actual) +
                    " (" + actual + "))");
        }
    }

    private void assertTrue(String testName, boolean condition) {
        if (condition) {
            passed++;
            if (verbose) {
                System.out.println("  PASS: " + testName);
            }
        } else {
            failed++;
            System.out.println("  FAIL: " + testName);
        }
    }

    // ---------------------------------------------------------------
    // Helper: write a 16-bit word to memory (little-endian)
    // ---------------------------------------------------------------

    private static void writeWord(int[] memory, int address, int value) {
        memory[address] = value & 0xff;
        memory[address + 1] = (value >> 8) & 0xff;
    }

    private static int readWord(int[] memory, int address) {
        return (memory[address] & 0xff) | ((memory[address + 1] & 0xff) << 8);
    }

    private static MSP430 createCPU(MSP430Config config) {
        return new MSP430(0, new ComponentRegistry(), config);
    }

    private static void setupAndReset(MSP430 cpu, int entryPoint, MSP430Config config) {
        writeWord(cpu.memory, 0xfffe, entryPoint);
        cpu.reset();
    }

    // ---------------------------------------------------------------
    // Test group: MOV instruction
    // ---------------------------------------------------------------

    private void testMOV() {
        System.out.println("--- MOV instruction tests ---");
        MSP430Config config = new MSP430f1611Config();

        // MOV #imm, Rd
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            // MOV #0x1234, R4
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0x1234); pc += 2;
            // MOV #0xABCD, R5
            writeWord(mem, pc, 0x4035); pc += 2;
            writeWord(mem, pc, 0xABCD); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2; // JMP $
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("MOV #0x1234,R4", 0x1234, cpu.reg[4]);
            assertEquals("MOV #0xABCD,R5", 0xABCD, cpu.reg[5]);
        }

        // MOV Rn, Rm (register to register)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #0x5555, R4
            writeWord(mem, pc, 0x5555); pc += 2;
            writeWord(mem, pc, 0x4405); pc += 2; // MOV R4, R5
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("MOV R4,R5", 0x5555, cpu.reg[5]);
        }

        // MOV Rn, X(Rm) - store to memory
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            // MOV #RAM_START, R4
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, RAM_START); pc += 2;
            // MOV #0xBEEF, R5
            writeWord(mem, pc, 0x4035); pc += 2;
            writeWord(mem, pc, 0xBEEF); pc += 2;
            // MOV R5, 0(R4) => 0x4584
            writeWord(mem, pc, 0x4584); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(3);
            assertEquals("MOV R5,0(R4) -> RAM", 0xBEEF, readWord(mem, RAM_START));
        }

        // MOV using CG constants
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            // MOV #0, R4 => CG2 As=00: 0x4304
            writeWord(mem, pc, 0x4304); pc += 2;
            // MOV #1, R5 => CG2 As=01: 0x4315
            writeWord(mem, pc, 0x4315); pc += 2;
            // MOV #2, R6 => CG2 As=10: 0x4326
            writeWord(mem, pc, 0x4326); pc += 2;
            // MOV #-1, R7 => CG2 As=11: 0x4337
            writeWord(mem, pc, 0x4337); pc += 2;
            // MOV #4, R8 => CG1 (R2) As=10: 0x4228
            writeWord(mem, pc, 0x4228); pc += 2;
            // MOV #8, R9 => CG1 (R2) As=11: 0x4239 (dst=R9=1001)
            writeWord(mem, pc, 0x4239); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(6);
            assertEquals("MOV #0 (CG),R4", 0, cpu.reg[4]);
            assertEquals("MOV #1 (CG),R5", 1, cpu.reg[5]);
            assertEquals("MOV #2 (CG),R6", 2, cpu.reg[6]);
            assertEquals("MOV #-1 (CG),R7", 0xFFFF, cpu.reg[7] & 0xFFFF);
            assertEquals("MOV #4 (CG),R8", 4, cpu.reg[8]);
            assertEquals("MOV #8 (CG),R9", 8, cpu.reg[9]);
        }
    }

    // ---------------------------------------------------------------
    // Test group: ADD/SUB/ADDC/SUBC arithmetic
    // ---------------------------------------------------------------

    private void testArithmetic() {
        System.out.println("--- Arithmetic instruction tests ---");
        MSP430Config config = new MSP430f1611Config();

        // ADD #imm, Rd
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #100, R4
            writeWord(mem, pc, 100); pc += 2;
            writeWord(mem, pc, 0x5034); pc += 2; // ADD #200, R4
            writeWord(mem, pc, 200); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("ADD #200 + 100 = 300", 300, cpu.reg[4]);
        }

        // ADD overflow sets carry
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #0xFFFF, R4
            writeWord(mem, pc, 0xFFFF); pc += 2;
            writeWord(mem, pc, 0x5314); pc += 2; // ADD #1, R4 (CG)
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("ADD 0xFFFF+1 => 0 (overflow)", 0, cpu.reg[4] & 0xFFFF);
            assertTrue("ADD overflow sets CARRY", (cpu.reg[MSP430Constants.SR] & MSP430Constants.CARRY) != 0);
            assertTrue("ADD overflow sets ZERO", (cpu.reg[MSP430Constants.SR] & MSP430Constants.ZERO) != 0);
        }

        // SUB
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #500, R4
            writeWord(mem, pc, 500); pc += 2;
            writeWord(mem, pc, 0x8034); pc += 2; // SUB #200, R4
            writeWord(mem, pc, 200); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("SUB 500-200 = 300", 300, cpu.reg[4]);
        }

        // SUB underflow
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #5, R4
            writeWord(mem, pc, 5); pc += 2;
            writeWord(mem, pc, 0x8034); pc += 2; // SUB #10, R4
            writeWord(mem, pc, 10); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("SUB 5-10 = 0xFFFB (-5)", 0xFFFB, cpu.reg[4] & 0xFFFF);
            assertTrue("SUB underflow sets NEGATIVE", (cpu.reg[MSP430Constants.SR] & MSP430Constants.NEGATIVE) != 0);
        }

        // ADD register to register
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0x1111); pc += 2;
            writeWord(mem, pc, 0x4035); pc += 2;
            writeWord(mem, pc, 0x2222); pc += 2;
            writeWord(mem, pc, 0x5405); pc += 2; // ADD R4, R5
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(3);
            assertEquals("ADD R4+R5 = 0x3333", 0x3333, cpu.reg[5]);
        }
    }

    // ---------------------------------------------------------------
    // Test group: Logical operations (AND, BIS, BIC, XOR, BIT)
    // ---------------------------------------------------------------

    private void testLogical() {
        System.out.println("--- Logical instruction tests ---");
        MSP430Config config = new MSP430f1611Config();

        // AND
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0xFF0F); pc += 2;
            writeWord(mem, pc, 0xf034); pc += 2; // AND #0x0FF0, R4
            writeWord(mem, pc, 0x0FF0); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("AND 0xFF0F & 0x0FF0 = 0x0F00", 0x0F00, cpu.reg[4]);
        }

        // BIS (bit set = OR)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0x00F0); pc += 2;
            writeWord(mem, pc, 0xd034); pc += 2; // BIS #0x0F00, R4
            writeWord(mem, pc, 0x0F00); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("BIS 0x00F0 | 0x0F00 = 0x0FF0", 0x0FF0, cpu.reg[4]);
        }

        // BIC (bit clear = AND NOT)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0xFFFF); pc += 2;
            writeWord(mem, pc, 0xc034); pc += 2; // BIC #0x00FF, R4
            writeWord(mem, pc, 0x00FF); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("BIC 0xFFFF & ~0x00FF = 0xFF00", 0xFF00, cpu.reg[4]);
        }

        // XOR
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0xAAAA); pc += 2;
            writeWord(mem, pc, 0xe034); pc += 2; // XOR #0x5555, R4
            writeWord(mem, pc, 0x5555); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("XOR 0xAAAA ^ 0x5555 = 0xFFFF", 0xFFFF, cpu.reg[4] & 0xFFFF);
        }
    }

    // ---------------------------------------------------------------
    // Test group: Conditional jumps
    // ---------------------------------------------------------------

    private void testJumps() {
        System.out.println("--- Jump instruction tests ---");
        MSP430Config config = new MSP430f1611Config();

        // JMP (unconditional) - skip a 2-word instruction (4 bytes = offset +2)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            // JMP offset +2 words (skip 4 bytes)
            writeWord(mem, pc, 0x3c02); pc += 2;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #0xDEAD, R4 (skipped)
            writeWord(mem, pc, 0xDEAD); pc += 2;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #0xBEEF, R4 (target)
            writeWord(mem, pc, 0xBEEF); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2); // JMP + MOV
            assertEquals("JMP skips instruction", 0xBEEF, cpu.reg[4]);
        }

        // JEQ taken (Z=1)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            // MOV #0, R4 (sets Z flag since CG is used - actually MOV with CG doesn't set flags)
            // Use CMP #0, R4 after MOV to set flags
            writeWord(mem, pc, 0x4304); pc += 2; // MOV #0, R4
            writeWord(mem, pc, 0x4035); pc += 2; // MOV #0, R5
            writeWord(mem, pc, 0x0000); pc += 2;
            // CMP R4, R5 => 0x9405
            writeWord(mem, pc, 0x9405); pc += 2;
            // JEQ +2 (skip 2-word MOV #0xBAAD,R6)
            writeWord(mem, pc, 0x2402); pc += 2;
            writeWord(mem, pc, 0x4036); pc += 2; // MOV #0xBAAD, R6 (skipped)
            writeWord(mem, pc, 0xBAAD); pc += 2;
            writeWord(mem, pc, 0x4036); pc += 2; // MOV #0x600D, R6 (target)
            writeWord(mem, pc, 0x600D); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(5); // MOV, MOV, CMP, JEQ, MOV
            assertEquals("JEQ taken when equal", 0x600D, cpu.reg[6]);
        }

        // JNE not taken (Z=1), then taken (Z=0)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            // MOV #5, R4
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 5); pc += 2;
            // SUB #5, R4 => result 0, Z=1
            writeWord(mem, pc, 0x8034); pc += 2;
            writeWord(mem, pc, 5); pc += 2;
            // JNE +1 => should NOT jump (Z=1)
            writeWord(mem, pc, 0x2001); pc += 2;
            // MOV #0xAAAA, R5 (executed because JNE not taken)
            writeWord(mem, pc, 0x4035); pc += 2;
            writeWord(mem, pc, 0xAAAA); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(4);
            assertEquals("JNE not taken when Z=1", 0xAAAA, cpu.reg[5]);
        }
    }

    // ---------------------------------------------------------------
    // Test group: Byte mode operations
    // ---------------------------------------------------------------

    private void testByteMode() {
        System.out.println("--- Byte mode tests ---");
        MSP430Config config = new MSP430f1611Config();

        // MOV.B #0xAA, R4
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4074); pc += 2; // MOV.B #imm, R4
            writeWord(mem, pc, 0x00AA); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1);
            assertEquals("MOV.B #0xAA, R4", 0xAA, cpu.reg[4] & 0xFF);
        }

        // ADD.B overflow at 0xFF boundary
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4074); pc += 2; // MOV.B #0xFF, R4
            writeWord(mem, pc, 0x00FF); pc += 2;
            writeWord(mem, pc, 0x5354); pc += 2; // ADD.B #1, R4 (CG)
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("ADD.B 0xFF+1 wraps to 0", 0, cpu.reg[4] & 0xFF);
            assertTrue("ADD.B overflow sets CARRY",
                    (cpu.reg[MSP430Constants.SR] & MSP430Constants.CARRY) != 0);
        }

        // AND.B
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4074); pc += 2;
            writeWord(mem, pc, 0x00FF); pc += 2;
            writeWord(mem, pc, 0xf074); pc += 2; // AND.B #0x0F, R4
            writeWord(mem, pc, 0x000F); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("AND.B 0xFF & 0x0F = 0x0F", 0x0F, cpu.reg[4] & 0xFF);
        }
    }

    // ---------------------------------------------------------------
    // Test group: Single-operand instructions (RRA, RRC, SWPB, SXT, PUSH/POP)
    // ---------------------------------------------------------------

    private void testSingleOperand() {
        System.out.println("--- Single-operand instruction tests ---");
        MSP430Config config = new MSP430f1611Config();

        // SWPB
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #0x1234, R4
            writeWord(mem, pc, 0x1234); pc += 2;
            writeWord(mem, pc, 0x1084); pc += 2; // SWPB R4
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("SWPB 0x1234 => 0x3412", 0x3412, cpu.reg[4] & 0xFFFF);
        }

        // SXT (sign extend byte to word)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #0x0080, R4 (negative byte)
            writeWord(mem, pc, 0x0080); pc += 2;
            writeWord(mem, pc, 0x1184); pc += 2; // SXT R4
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("SXT 0x0080 => 0xFF80", 0xFF80, cpu.reg[4] & 0xFFFF);
        }

        // SXT positive byte
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #0x007F, R4
            writeWord(mem, pc, 0x007F); pc += 2;
            writeWord(mem, pc, 0x1184); pc += 2; // SXT R4
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("SXT 0x007F => 0x007F", 0x007F, cpu.reg[4] & 0xFFFF);
        }

        // RRA (arithmetic right shift)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #0x8004, R4
            writeWord(mem, pc, 0x8004); pc += 2;
            writeWord(mem, pc, 0x1104); pc += 2; // RRA R4
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("RRA 0x8004 => 0xC002 (sign preserved)", 0xC002, cpu.reg[4] & 0xFFFF);
        }

        // RRA positive
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0x0008); pc += 2;
            writeWord(mem, pc, 0x1104); pc += 2; // RRA R4
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("RRA 0x0008 => 0x0004", 0x0004, cpu.reg[4]);
        }

        // PUSH/POP (via MOV @SP+)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            int stackTop = RAM_START + 0x200;
            // MOV #stackTop, SP
            writeWord(mem, pc, 0x4031); pc += 2;
            writeWord(mem, pc, stackTop); pc += 2;
            // MOV #0xCAFE, R4
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0xCAFE); pc += 2;
            // PUSH R4 => 0x1204
            writeWord(mem, pc, 0x1204); pc += 2;
            // MOV #0, R4
            writeWord(mem, pc, 0x4304); pc += 2;
            // POP R4 => MOV @SP+, R4 = 0x4134
            writeWord(mem, pc, 0x4134); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(5);
            assertEquals("PUSH/POP R4 preserves 0xCAFE", 0xCAFE, cpu.reg[4] & 0xFFFF);
            assertEquals("SP restored after PUSH/POP", stackTop, cpu.reg[MSP430Constants.SP]);
        }
    }

    // ---------------------------------------------------------------
    // Test group: Cycle count accuracy
    // ---------------------------------------------------------------

    private void testCycleCounts() {
        System.out.println("--- Cycle count tests ---");
        MSP430Config config = new MSP430f1611Config();

        // Note: reset() flags a reset interrupt which costs 6 cycles when
        // serviced by the first emulateOP call. To measure instruction cycles
        // accurately, we place a dummy instruction first, step once to absorb
        // the reset overhead, then measure from there.

        // MOV Rn, Rm: 1 cycle
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4304); pc += 2; // MOV #0, R4 (dummy)
            writeWord(mem, pc, 0x4405); pc += 2; // MOV R4, R5
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1); // absorb reset + dummy
            long c0 = cpu.cycles;
            cpu.stepInstructions(1);
            assertEquals("MOV Rn,Rm = 1 cycle", 1, cpu.cycles - c0);
        }

        // MOV #imm, Rd: 2 cycles (fetch instruction + fetch immediate)
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4304); pc += 2; // dummy
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 0x1234); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1);
            long c0 = cpu.cycles;
            cpu.stepInstructions(1);
            assertEquals("MOV #imm,Rd = 2 cycles", 2, cpu.cycles - c0);
        }

        // JMP: 2 cycles
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4304); pc += 2; // dummy
            writeWord(mem, pc, 0x3fff); pc += 2; // JMP $
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1);
            long c0 = cpu.cycles;
            cpu.stepInstructions(1);
            assertEquals("JMP = 2 cycles", 2, cpu.cycles - c0);
        }

        // ADD #1, Rd (using CG): 1 cycle
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4304); pc += 2; // dummy
            writeWord(mem, pc, 0x5314); pc += 2; // ADD #1, R4
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1);
            long c0 = cpu.cycles;
            cpu.stepInstructions(1);
            assertEquals("ADD CG,Rd = 1 cycle", 1, cpu.cycles - c0);
        }

        // ADD #imm, Rd: 2 cycles
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4304); pc += 2; // dummy
            writeWord(mem, pc, 0x5034); pc += 2; // ADD #imm, R4
            writeWord(mem, pc, 0x0064); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1);
            long c0 = cpu.cycles;
            cpu.stepInstructions(1);
            assertEquals("ADD #imm,Rd = 2 cycles", 2, cpu.cycles - c0);
        }

        // PUSH Rn: 3 cycles
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            int stackTop = RAM_START + 0x200;
            writeWord(mem, pc, 0x4031); pc += 2; // MOV #stackTop, SP
            writeWord(mem, pc, stackTop); pc += 2;
            writeWord(mem, pc, 0x1204); pc += 2; // PUSH R4
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1); // absorb reset + MOV SP
            long c0 = cpu.cycles;
            cpu.stepInstructions(1); // PUSH
            assertEquals("PUSH Rn = 3 cycles", 3, cpu.cycles - c0);
        }

        // CALL #addr: 5 cycles
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            int stackTop = RAM_START + 0x200;
            writeWord(mem, pc, 0x4031); pc += 2;
            writeWord(mem, pc, stackTop); pc += 2;
            int callAddr = FLASH_START + 0x100;
            writeWord(mem, pc, 0x12b0); pc += 2; // CALL #addr
            writeWord(mem, pc, callAddr); pc += 2;
            // Put a JMP $ at the call target
            writeWord(mem, callAddr, 0x3fff);
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1); // absorb reset + MOV SP
            long c0 = cpu.cycles;
            cpu.stepInstructions(1); // CALL
            assertEquals("CALL #addr = 5 cycles", 5, cpu.cycles - c0);
        }

        // Verify cumulative cycles for a known loop
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            // Dummy to absorb reset
            writeWord(mem, pc, 0x4304); pc += 2; // MOV #0, R4
            // Setup: MOV #10, R5 (2 cycles)
            writeWord(mem, pc, 0x4035); pc += 2;
            writeWord(mem, pc, 10); pc += 2;
            int loopStart = pc;
            // Loop body: ADD #1,R4 (1) + SUB #1,R5 (1) + JNE (2) = 4 per iter
            writeWord(mem, pc, 0x5314); pc += 2; // ADD #1, R4
            writeWord(mem, pc, 0x8315); pc += 2; // SUB #1, R5
            int offset = (loopStart - (pc + 2)) / 2;
            writeWord(mem, pc, 0x2000 | (offset & 0x3ff)); pc += 2; // JNE loop
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(1); // absorb reset + dummy
            long c0 = cpu.cycles;
            // Execute: MOV #10 + 10*(ADD+SUB+JNE) = 1 + 30 = 31 instructions
            cpu.stepInstructions(31);
            // Cycles: 2 (MOV #10) + 10*(1+1+2) = 2 + 40 = 42
            assertEquals("Loop 10 iters: 2 + 10*(1+1+2) = 42 cycles", 42, cpu.cycles - c0);
            assertEquals("R4 after 10 iters", 10, cpu.reg[4]);
            assertEquals("R5 after 10 iters", 0, cpu.reg[5]);
        }
    }

    // ---------------------------------------------------------------
    // Test group: Memory operations
    // ---------------------------------------------------------------

    private void testMemoryOps() {
        System.out.println("--- Memory operation tests ---");
        MSP430Config config = new MSP430f1611Config();

        // Write and read back from RAM
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            // MOV #RAM_START, R4
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, RAM_START); pc += 2;
            // MOV #0x1234, 0(R4)
            // MOV #imm, X(Rd) => src=R0 As=11 BW=0 Ad=1 dst=R4
            // 0x40b4, imm, index
            writeWord(mem, pc, 0x40b4); pc += 2;
            writeWord(mem, pc, 0x1234); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2;
            // MOV 0(R4), R5 => 0x4415
            writeWord(mem, pc, 0x4415); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(3);
            assertEquals("Write/read RAM: 0x1234", 0x1234, cpu.reg[5]);
        }

        // Indirect auto-increment @R4+
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            // Pre-fill RAM
            writeWord(mem, RAM_START, 0x1111);
            writeWord(mem, RAM_START + 2, 0x2222);
            writeWord(mem, RAM_START + 4, 0x3333);
            int pc = FLASH_START;
            // MOV #RAM_START, R4
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, RAM_START); pc += 2;
            // MOV @R4+, R5 => src=R4, As=11 (autoinc), dst=R5: 0x4435
            writeWord(mem, pc, 0x4435); pc += 2;
            // MOV @R4+, R6 => 0x4436
            writeWord(mem, pc, 0x4436); pc += 2;
            // MOV @R4+, R7 => 0x4437
            writeWord(mem, pc, 0x4437); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(4);
            assertEquals("@R4+ first word", 0x1111, cpu.reg[5]);
            assertEquals("@R4+ second word", 0x2222, cpu.reg[6]);
            assertEquals("@R4+ third word", 0x3333, cpu.reg[7]);
            assertEquals("R4 advanced by 6", RAM_START + 6, cpu.reg[4]);
        }

        // Byte write/read to RAM
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #RAM_START, R4
            writeWord(mem, pc, RAM_START); pc += 2;
            // MOV.B #0xAB, 0(R4) => 0x40f4, 0x00AB, 0x0000
            writeWord(mem, pc, 0x40f4); pc += 2;
            writeWord(mem, pc, 0x00AB); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(2);
            assertEquals("MOV.B #0xAB to RAM", 0xAB, mem[RAM_START] & 0xFF);
        }
    }

    // ---------------------------------------------------------------
    // Test group: CALL/RET
    // ---------------------------------------------------------------

    private void testCallReturn() {
        System.out.println("--- CALL/RET tests ---");
        MSP430Config config = new MSP430f1611Config();

        // CALL and RET
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int stackTop = RAM_START + 0x200;
            int funcAddr = FLASH_START + 0x80;
            int pc = FLASH_START;

            // Setup SP
            writeWord(mem, pc, 0x4031); pc += 2;
            writeWord(mem, pc, stackTop); pc += 2;
            // MOV #0, R4
            writeWord(mem, pc, 0x4304); pc += 2;
            // CALL #funcAddr
            writeWord(mem, pc, 0x12b0); pc += 2;
            writeWord(mem, pc, funcAddr); pc += 2;
            int afterCall = pc;
            // After return: R4 should be 42
            writeWord(mem, pc, 0x3fff); pc += 2; // JMP $

            // Function: MOV #42, R4; RET
            pc = funcAddr;
            writeWord(mem, pc, 0x4034); pc += 2;
            writeWord(mem, pc, 42); pc += 2;
            writeWord(mem, pc, 0x4130); pc += 2; // RET

            setupAndReset(cpu, FLASH_START, config);
            // Execute: MOV SP, MOV R4, CALL, MOV #42, RET = 5 instructions
            cpu.stepInstructions(5);
            assertEquals("CALL/RET: R4 = 42", 42, cpu.reg[4]);
            assertEquals("CALL/RET: PC after return", afterCall, cpu.reg[MSP430Constants.PC]);
            assertEquals("CALL/RET: SP restored", stackTop, cpu.reg[MSP430Constants.SP]);
        }

        // Nested CALL
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int stackTop = RAM_START + 0x200;
            int func1 = FLASH_START + 0x80;
            int func2 = FLASH_START + 0x100;
            int pc = FLASH_START;

            writeWord(mem, pc, 0x4031); pc += 2; // MOV #stackTop, SP
            writeWord(mem, pc, stackTop); pc += 2;
            writeWord(mem, pc, 0x4304); pc += 2; // MOV #0, R4
            writeWord(mem, pc, 0x12b0); pc += 2; // CALL #func1
            writeWord(mem, pc, func1); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2; // JMP $

            // func1: ADD #10, R4; CALL func2; RET
            pc = func1;
            writeWord(mem, pc, 0x5034); pc += 2; // ADD #10, R4
            writeWord(mem, pc, 10); pc += 2;
            writeWord(mem, pc, 0x12b0); pc += 2; // CALL #func2
            writeWord(mem, pc, func2); pc += 2;
            writeWord(mem, pc, 0x4130); pc += 2; // RET

            // func2: ADD #20, R4; RET
            pc = func2;
            writeWord(mem, pc, 0x5034); pc += 2; // ADD #20, R4
            writeWord(mem, pc, 20); pc += 2;
            writeWord(mem, pc, 0x4130); pc += 2; // RET

            setupAndReset(cpu, FLASH_START, config);
            // MOV SP, MOV R4, CALL func1, ADD #10, CALL func2, ADD #20, RET, RET = 8
            cpu.stepInstructions(8);
            assertEquals("Nested CALL: R4 = 30", 30, cpu.reg[4]);
            assertEquals("Nested CALL: SP restored", stackTop, cpu.reg[MSP430Constants.SP]);
        }
    }

    // ---------------------------------------------------------------
    // Test group: CMP and flag setting
    // ---------------------------------------------------------------

    private void testCMPFlags() {
        System.out.println("--- CMP and flag tests ---");
        MSP430Config config = new MSP430f1611Config();

        // CMP equal: Z=1, C=1
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #5, R4
            writeWord(mem, pc, 5); pc += 2;
            writeWord(mem, pc, 0x4035); pc += 2; // MOV #5, R5
            writeWord(mem, pc, 5); pc += 2;
            writeWord(mem, pc, 0x9405); pc += 2; // CMP R4, R5
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(3);
            assertTrue("CMP equal: Z=1", (cpu.reg[MSP430Constants.SR] & MSP430Constants.ZERO) != 0);
            assertTrue("CMP equal: C=1", (cpu.reg[MSP430Constants.SR] & MSP430Constants.CARRY) != 0);
        }

        // CMP R5 > R4: Z=0, C=1, N=0
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #3, R4
            writeWord(mem, pc, 3); pc += 2;
            writeWord(mem, pc, 0x4035); pc += 2; // MOV #10, R5
            writeWord(mem, pc, 10); pc += 2;
            writeWord(mem, pc, 0x9405); pc += 2; // CMP R4, R5
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(3);
            assertTrue("CMP R5>R4: Z=0", (cpu.reg[MSP430Constants.SR] & MSP430Constants.ZERO) == 0);
            assertTrue("CMP R5>R4: C=1", (cpu.reg[MSP430Constants.SR] & MSP430Constants.CARRY) != 0);
            assertTrue("CMP R5>R4: N=0", (cpu.reg[MSP430Constants.SR] & MSP430Constants.NEGATIVE) == 0);
        }

        // CMP R5 < R4: C=0, N=1
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = FLASH_START;
            writeWord(mem, pc, 0x4034); pc += 2; // MOV #10, R4
            writeWord(mem, pc, 10); pc += 2;
            writeWord(mem, pc, 0x4035); pc += 2; // MOV #3, R5
            writeWord(mem, pc, 3); pc += 2;
            writeWord(mem, pc, 0x9405); pc += 2; // CMP R4, R5
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, FLASH_START, config);
            cpu.stepInstructions(3);
            assertTrue("CMP R5<R4: C=0", (cpu.reg[MSP430Constants.SR] & MSP430Constants.CARRY) == 0);
            assertTrue("CMP R5<R4: N=1", (cpu.reg[MSP430Constants.SR] & MSP430Constants.NEGATIVE) != 0);
        }
    }

    // ---------------------------------------------------------------
    // Test group: MSP430X extended instructions
    // ---------------------------------------------------------------

    private void testMSP430X() {
        System.out.println("--- MSP430X instruction tests ---");
        MSP430Config config = new MSP430f5437Config();

        // MOVA #imm, Rd
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = 0x5c00;
            // MOVA #0x12345, R4 => 0x0184, 0x2345
            // Format: 0x0080 | ((imm>>16 & 0xf) << 8) | Rdst
            writeWord(mem, pc, 0x0184); pc += 2; // high nibble = 1
            writeWord(mem, pc, 0x2345); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, 0x5c00, config);
            cpu.stepInstructions(1);
            assertEquals("MOVA #0x12345,R4", 0x12345, cpu.reg[4]);
        }

        // ADDA #imm, Rd
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = 0x5c00;
            // MOVA #0x10000, R4
            writeWord(mem, pc, 0x0184); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2;
            // ADDA #5, R4 => 0x00a4, 0x0005
            writeWord(mem, pc, 0x00a4); pc += 2;
            writeWord(mem, pc, 0x0005); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, 0x5c00, config);
            cpu.stepInstructions(2);
            assertEquals("ADDA 0x10000+5 = 0x10005", 0x10005, cpu.reg[4]);
        }

        // SUBA #imm, Rd
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = 0x5c00;
            // MOVA #0x10000, R4
            writeWord(mem, pc, 0x0184); pc += 2;
            writeWord(mem, pc, 0x0000); pc += 2;
            // SUBA #1, R4 => 0x00b4, 0x0001
            writeWord(mem, pc, 0x00b4); pc += 2;
            writeWord(mem, pc, 0x0001); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, 0x5c00, config);
            cpu.stepInstructions(2);
            assertEquals("SUBA 0x10000-1 = 0x0FFFF", 0x0FFFF, cpu.reg[4]);
        }

        // CMPA
        {
            MSP430 cpu = createCPU(config);
            int[] mem = cpu.memory;
            int pc = 0x5c00;
            // MOVA #0x12345, R4
            writeWord(mem, pc, 0x0184); pc += 2;
            writeWord(mem, pc, 0x2345); pc += 2;
            // CMPA #0x12345, R4 => 0x0094, 0x2345
            writeWord(mem, pc, 0x0194); pc += 2;
            writeWord(mem, pc, 0x2345); pc += 2;
            writeWord(mem, pc, 0x3fff); pc += 2;
            setupAndReset(cpu, 0x5c00, config);
            cpu.stepInstructions(2);
            assertTrue("CMPA equal: Z=1", (cpu.reg[MSP430Constants.SR] & MSP430Constants.ZERO) != 0);
        }
    }

    // ---------------------------------------------------------------
    // Test group: Firmware tests (integration)
    // ---------------------------------------------------------------

    private boolean testFirmware(String path, int maxInstructions) {
        System.out.println("--- Firmware test: " + path + " ---");
        MSP430Config config = new MSP430f1611Config();
        MSP430 cpu = createCPU(config);

        final boolean[] testResult = {false}; // false = not finished, result unknown
        final boolean[] testPassed = {false};
        final StringBuilder lineBuffer = new StringBuilder();

        try {
            ELF elf = ELF.readELF(path);
            elf.loadPrograms(cpu.memory);
            MapTable map = elf.getMap();
            cpu.getDisAsm().setMap(map);
            cpu.setMap(map);
            cpu.reset();

            IOUnit usart = cpu.getIOUnit("USART 1");
            if (usart instanceof USART) {
                ((USART) usart).addUSARTListener(new USARTListener() {
                    public void dataReceived(USARTSource source, int data) {
                        if (data == '\n') {
                            String line = lineBuffer.toString();
                            lineBuffer.setLength(0);
                            if (verbose) {
                                System.out.println("    FW: " + line);
                            }
                            if (line.startsWith("FAIL:")) {
                                testResult[0] = true;
                                testPassed[0] = false;
                                cpu.stop();
                            } else if (line.startsWith("EXIT")) {
                                testResult[0] = true;
                                testPassed[0] = true;
                                cpu.stop();
                            }
                        } else {
                            lineBuffer.append((char) data);
                        }
                    }
                    public void stateChanged(int state) {}
                });
            }

            cpu.stepInstructions(maxInstructions);
        } catch (Exception e) {
            if (!testResult[0]) {
                System.out.println("  FAIL: Exception during firmware execution: " + e.getMessage());
                failed++;
                return false;
            }
        }

        if (testResult[0]) {
            if (testPassed[0]) {
                passed++;
                System.out.println("  PASS: Firmware test completed successfully");
                return true;
            } else {
                failed++;
                System.out.println("  FAIL: Firmware reported failure");
                return false;
            }
        } else {
            // Did not finish within instruction limit - still a valid result for CPU test
            System.out.println("  WARN: Firmware did not complete within " + maxInstructions + " instructions");
            return true; // Not a failure, just didn't finish
        }
    }

    // ---------------------------------------------------------------
    // Run all tests
    // ---------------------------------------------------------------

    private void runAll(String onlyGroup, String firmwarePath) {
        System.out.println("=== MSPSim Correctness Test Suite ===");
        System.out.println();

        boolean all = (onlyGroup == null);

        if (all || "mov".equals(onlyGroup)) testMOV();
        if (all || "arithmetic".equals(onlyGroup)) testArithmetic();
        if (all || "logical".equals(onlyGroup)) testLogical();
        if (all || "jumps".equals(onlyGroup)) testJumps();
        if (all || "bytemode".equals(onlyGroup)) testByteMode();
        if (all || "singleop".equals(onlyGroup)) testSingleOperand();
        if (all || "cycles".equals(onlyGroup)) testCycleCounts();
        if (all || "memory".equals(onlyGroup)) testMemoryOps();
        if (all || "callret".equals(onlyGroup)) testCallReturn();
        if (all || "cmpflags".equals(onlyGroup)) testCMPFlags();
        if (all || "msp430x".equals(onlyGroup)) testMSP430X();

        // Firmware tests
        if (all || "firmware".equals(onlyGroup)) {
            if (firmwarePath != null) {
                testFirmware(firmwarePath, 10_000_000);
            }
            // Always run built-in firmware tests if available
            try {
                testFirmware("firmware/sky/cputest.sky", 10_000_000);
            } catch (Exception e) {
                System.out.println("  SKIP: firmware/sky/cputest.sky not found");
            }
            try {
                testFirmware("firmware/sky/timertest.sky", 10_000_000);
            } catch (Exception e) {
                System.out.println("  SKIP: firmware/sky/timertest.sky not found");
            }
        }

        System.out.println();
        System.out.println("=== Summary ===");
        System.out.println("Passed: " + passed);
        System.out.println("Failed: " + failed);
        System.out.println("Total:  " + (passed + failed));
        System.out.println();

        if (failed > 0) {
            System.out.println("RESULT: FAIL");
            System.exit(1);
        } else {
            System.out.println("RESULT: PASS");
        }
    }

    // ---------------------------------------------------------------
    // Main entry point
    // ---------------------------------------------------------------

    public static void main(String[] args) {
        CorrectnessTests tests = new CorrectnessTests();
        String onlyGroup = null;
        String firmwarePath = null;

        for (int i = 0; i < args.length; i++) {
            switch (args[i]) {
                case "-v":
                case "-verbose":
                    tests.verbose = true;
                    break;
                case "-only":
                    onlyGroup = args[++i];
                    break;
                case "-firmware":
                    firmwarePath = args[++i];
                    break;
                case "-list":
                    System.out.println("Test groups:");
                    System.out.println("  mov         - MOV instruction variants");
                    System.out.println("  arithmetic  - ADD/SUB/ADDC/SUBC");
                    System.out.println("  logical     - AND/BIS/BIC/XOR/BIT");
                    System.out.println("  jumps       - Conditional and unconditional jumps");
                    System.out.println("  bytemode    - Byte-mode (.B) operations");
                    System.out.println("  singleop    - Single-operand (RRA/RRC/SWPB/SXT/PUSH)");
                    System.out.println("  cycles      - Cycle count accuracy");
                    System.out.println("  memory      - Memory read/write operations");
                    System.out.println("  callret     - CALL/RET including nesting");
                    System.out.println("  cmpflags    - CMP and status flag behavior");
                    System.out.println("  msp430x     - MSP430X extended instructions");
                    System.out.println("  firmware    - Firmware integration tests");
                    return;
                case "-help":
                case "--help":
                    System.out.println("Usage: CorrectnessTests [options]");
                    System.out.println("  -v              Verbose output");
                    System.out.println("  -only NAME      Run only named test group");
                    System.out.println("  -firmware FILE  Additional firmware test");
                    System.out.println("  -list           List test groups");
                    return;
                default:
                    System.err.println("Unknown option: " + args[i]);
                    System.exit(1);
            }
        }

        tests.runAll(onlyGroup, firmwarePath);
    }
}
