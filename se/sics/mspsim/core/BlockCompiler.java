package se.sics.mspsim.core;

import org.objectweb.asm.ClassWriter;
import org.objectweb.asm.Label;
import org.objectweb.asm.MethodVisitor;
import org.objectweb.asm.Opcodes;

import se.sics.mspsim.core.Memory.AccessMode;

/**
 * JIT compiler: generates JVM bytecode for a BasicBlock.
 *
 * The generated class implements CompiledBlock and contains an execute(MSP430Core)
 * method that directly manipulates core.reg[], core.cycles, and calls
 * core.readMem()/core.writeMem()/core.executeDecoded() as needed.
 *
 * Instructions that can be inlined (hot path):
 *   - Register-to-register two-op ALU (MOV, ADD, SUB, CMP, AND, XOR, BIS, BIC, BIT, ADDC, SUBC, DADD)
 *   - Immediate-to-register two-op (srcMode == AM_IND_AUTOINC && srcReg == PC, dstRegMode, no extWord)
 *   - Jump instructions (all 8 conditions)
 *   - Register-mode single-op (RRC, RRA, SWPB, SXT)
 *
 * Everything else falls back to core.executeDecoded(di).
 */
final class BlockCompiler implements MSP430Constants, Opcodes {

    // Resolve ambiguity: MSP430Constants.DADD (0xa) vs Opcodes.DADD (0x63)
    private static final int MSP_DADD = MSP430Constants.DADD;

    private static final String CORE = "se/sics/mspsim/core/MSP430Core";
    private static final String DI = "se/sics/mspsim/core/DecodedInstruction";
    private static final String COMPILED = "se/sics/mspsim/core/CompiledBlock";
    private static final String AM = "se/sics/mspsim/core/Memory$AccessMode";
    private static final String AT = "se/sics/mspsim/core/Memory$AccessType";

    private static int classCounter = 0;

    /**
     * Compile a BasicBlock into a CompiledBlock. Returns null if compilation fails.
     */
    static CompiledBlock compile(BasicBlock block, BlockClassLoader loader) {
        // Don't compile blocks where no instructions can be inlined
        boolean hasInlineable = false;
        for (int i = 0; i < block.length; i++) {
            if (canInline(block.instructions[i])) {
                hasInlineable = true;
                break;
            }
        }
        if (!hasInlineable) return null;

        try {
            String className = "se/sics/mspsim/core/JitBlock_" + (classCounter++);
            byte[] bytecode = generateBytecode(className, block);
            Class<?> clazz = loader.defineClass(className.replace('/', '.'), bytecode);
            return (CompiledBlock) clazz.getDeclaredConstructor(DecodedInstruction[].class)
                    .newInstance((Object) block.instructions);
        } catch (Exception e) {
            return null;
        }
    }

    private static byte[] generateBytecode(String className, BasicBlock block) {
        ClassWriter cw = new ClassWriter(ClassWriter.COMPUTE_FRAMES | ClassWriter.COMPUTE_MAXS);
        cw.visit(V11, ACC_PUBLIC | ACC_FINAL, className, null, "java/lang/Object",
                new String[]{COMPILED});

        // Field: DecodedInstruction[] instructions (for fallback)
        cw.visitField(ACC_PRIVATE | ACC_FINAL, "instructions",
                "[L" + DI + ";", null, null).visitEnd();

        // Constructor(DecodedInstruction[])
        generateConstructor(cw, className);

        // execute(MSP430Core) method
        generateExecute(cw, className, block);

        cw.visitEnd();
        return cw.toByteArray();
    }

    private static void generateConstructor(ClassWriter cw, String className) {
        MethodVisitor mv = cw.visitMethod(ACC_PUBLIC, "<init>",
                "([L" + DI + ";)V", null, null);
        mv.visitCode();
        mv.visitVarInsn(ALOAD, 0);
        mv.visitMethodInsn(INVOKESPECIAL, "java/lang/Object", "<init>", "()V", false);
        mv.visitVarInsn(ALOAD, 0);
        mv.visitVarInsn(ALOAD, 1);
        mv.visitFieldInsn(PUTFIELD, className, "instructions", "[L" + DI + ";");
        mv.visitInsn(RETURN);
        mv.visitMaxs(0, 0);
        mv.visitEnd();
    }

    /**
     * Local variable layout:
     *   0: this
     *   1: MSP430Core core
     *   2: int[] reg      (core.reg)
     *   3: long cycles    (core.cycles)
     *   5: int count      (instructions executed)
     *   6: int sr         (scratch for SR)
     *   7: int src        (scratch for source)
     *   8: int dst        (scratch for destination)
     *   9: int tmp        (scratch for SUB/SUBC overflow)
     */
    private static final int LV_THIS = 0;
    private static final int LV_CORE = 1;
    private static final int LV_REG = 2;
    private static final int LV_CYCLES = 3; // long, takes 3 and 4
    private static final int LV_COUNT = 5;
    private static final int LV_SR = 6;
    private static final int LV_SRC = 7;
    private static final int LV_DST = 8;
    private static final int LV_TMP = 9;

    private static void generateExecute(ClassWriter cw, String className, BasicBlock block) {
        MethodVisitor mv = cw.visitMethod(ACC_PUBLIC, "execute",
                "(L" + CORE + ";)I", null, null);
        mv.visitCode();

        // Guard: if (core.hasAnyRegisterMonitor) return 0;
        Label monitorOk = new Label();
        mv.visitVarInsn(ALOAD, LV_CORE);
        mv.visitFieldInsn(GETFIELD, CORE, "hasAnyRegisterMonitor", "Z");
        mv.visitJumpInsn(IFEQ, monitorOk);
        mv.visitInsn(ICONST_0);
        mv.visitInsn(IRETURN);
        mv.visitLabel(monitorOk);

        // int[] reg = core.reg;
        mv.visitVarInsn(ALOAD, LV_CORE);
        mv.visitFieldInsn(GETFIELD, CORE, "reg", "[I");
        mv.visitVarInsn(ASTORE, LV_REG);

        // long cycles = core.cycles;
        mv.visitVarInsn(ALOAD, LV_CORE);
        mv.visitFieldInsn(GETFIELD, CORE, "cycles", "J");
        mv.visitVarInsn(LSTORE, LV_CYCLES);

        // int count = 0;
        mv.visitInsn(ICONST_0);
        mv.visitVarInsn(ISTORE, LV_COUNT);

        // Generate code for each instruction in the block
        boolean prevWasFallback = false;
        for (int i = 0; i < block.length; i++) {
            DecodedInstruction di = block.instructions[i];
            int instrPC = block.pcAddresses[i];
            boolean inlined = canInline(di);

            // PC alignment check: needed after fallback instructions (which may change PC)
            // For consecutive inlined instructions, PC is set explicitly so no check needed
            if (i > 0 && prevWasFallback) {
                Label pcOk = new Label();
                mv.visitVarInsn(ALOAD, LV_REG);
                pushConst(mv, PC);
                mv.visitInsn(IALOAD);
                pushConst(mv, instrPC);
                mv.visitJumpInsn(IF_ICMPEQ, pcOk);
                // PC mismatch - write back and return count
                writeBackCycles(mv);
                mv.visitVarInsn(ILOAD, LV_COUNT);
                mv.visitInsn(IRETURN);
                mv.visitLabel(pcOk);
            }

            if (inlined) {
                emitInlinedInstruction(mv, className, di, instrPC, block, i);
            } else {
                emitFallbackInstruction(mv, className, di, instrPC, i);
            }
            prevWasFallback = !inlined;

            // count++
            mv.visitIincInsn(LV_COUNT, 1);

            // Event check: if (cycles >= core.nextEventCycles)
            Label noEvent = new Label();
            mv.visitVarInsn(LLOAD, LV_CYCLES);
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitFieldInsn(GETFIELD, CORE, "nextEventCycles", "J");
            mv.visitInsn(LCMP);
            mv.visitJumpInsn(IFLT, noEvent);
            // Write back cycles, then event loop
            writeBackCycles(mv);
            Label eventLoop = new Label();
            mv.visitLabel(eventLoop);
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitMethodInsn(INVOKEVIRTUAL, CORE, "executeEvents", "()V", false);
            // Re-check: while (core.cycles >= core.nextEventCycles)
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitFieldInsn(GETFIELD, CORE, "cycles", "J");
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitFieldInsn(GETFIELD, CORE, "nextEventCycles", "J");
            mv.visitInsn(LCMP);
            mv.visitJumpInsn(IFGE, eventLoop);
            // Reload cycles from core (events may have changed it)
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitFieldInsn(GETFIELD, CORE, "cycles", "J");
            mv.visitVarInsn(LSTORE, LV_CYCLES);
            mv.visitLabel(noEvent);

            // if (core.isStopping) { core.cycles = cycles; return -2; }
            Label notStopping = new Label();
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitFieldInsn(GETFIELD, CORE, "isStopping", "Z");
            mv.visitJumpInsn(IFEQ, notStopping);
            writeBackCycles(mv);
            pushConst(mv, -2);
            mv.visitInsn(IRETURN);
            mv.visitLabel(notStopping);

            // cpuOff check: only needed after fallback instructions
            // (inlined instructions never write to SR)
            if (!inlined) {
                Label notCpuOff = new Label();
                mv.visitVarInsn(ALOAD, LV_CORE);
                mv.visitFieldInsn(GETFIELD, CORE, "cpuOff", "Z");
                mv.visitJumpInsn(IFEQ, notCpuOff);
                writeBackCycles(mv);
                pushConst(mv, -1);
                mv.visitInsn(IRETURN);
                mv.visitLabel(notCpuOff);
            }
        }

        // Epilogue: core.cycles = cycles; return count;
        writeBackCycles(mv);
        mv.visitVarInsn(ILOAD, LV_COUNT);
        mv.visitInsn(IRETURN);

        mv.visitMaxs(0, 0);
        mv.visitEnd();
    }

    private static void writeBackCycles(MethodVisitor mv) {
        mv.visitVarInsn(ALOAD, LV_CORE);
        mv.visitVarInsn(LLOAD, LV_CYCLES);
        mv.visitFieldInsn(PUTFIELD, CORE, "cycles", "J");
    }

    private static boolean canInline(DecodedInstruction di) {
        if (di.extWord != 0) return false;

        if (di.category == DecodedInstruction.CAT_JUMP) return true;

        if (di.category == DecodedInstruction.CAT_TWO_OP) {
            // Reg-to-reg (or CG-to-reg): same preconditions as executeTwoOpRegDirect
            if (di.dstRegMode && (di.srcMode == AM_REG || di.srcIsCG)
                    && di.dstReg != PC && di.dstReg != SR) {
                return true;
            }
            // Immediate-to-register: srcMode == AM_IND_AUTOINC && srcReg == PC && dstRegMode
            if (di.dstRegMode && di.srcMode == AM_IND_AUTOINC && di.srcReg == PC
                    && di.dstReg != PC && di.dstReg != SR) {
                return true;
            }
        }

        if (di.category == DecodedInstruction.CAT_SINGLE_OP) {
            int op = di.operation;
            // Register-mode single-op: RRC, RRA, SWPB, SXT
            // srcMode holds 'ad' for single-op; must be AM_REG (register direct)
            if (di.dstRegMode && di.srcMode == AM_REG
                    && (op == RRC || op == RRA || op == SWPB || op == SXT)) {
                return true;
            }
        }
        return false;
    }

    private static void emitInlinedInstruction(MethodVisitor mv, String className,
            DecodedInstruction di, int instrPC, BasicBlock block, int instrIndex) {

        // Set reg[PC] = instrPC + sizeInBytes
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, PC);
        pushConst(mv, instrPC + di.sizeInBytes);
        mv.visitInsn(IASTORE);

        // core.instruction = di.instruction (for profiler/compat)
        mv.visitVarInsn(ALOAD, LV_CORE);
        pushConst(mv, di.instruction);
        mv.visitFieldInsn(PUTFIELD, CORE, "instruction", "I");

        if (di.category == DecodedInstruction.CAT_JUMP) {
            emitJump(mv, di, instrPC);
        } else if (di.category == DecodedInstruction.CAT_SINGLE_OP) {
            emitSingleOpInlined(mv, di);
        } else {
            // Two-op: determine source value and emit ALU
            emitTwoOpInlined(mv, di);
        }
    }

    private static void emitJump(MethodVisitor mv, DecodedInstruction di, int instrPC) {
        // cycles += 2
        mv.visitVarInsn(LLOAD, LV_CYCLES);
        mv.visitLdcInsn(2L);
        mv.visitInsn(LADD);
        mv.visitVarInsn(LSTORE, LV_CYCLES);

        int targetPC = instrPC + di.sizeInBytes + di.jmpOffset;

        if (di.jmpCondition == JMP) {
            // Unconditional jump
            mv.visitVarInsn(ALOAD, LV_REG);
            pushConst(mv, PC);
            pushConst(mv, targetPC);
            mv.visitInsn(IASTORE);
            return;
        }

        // Load SR
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        Label noJump = new Label();

        switch (di.jmpCondition) {
        case JNE: // jump if Z == 0
            mv.visitVarInsn(ILOAD, LV_SR);
            pushConst(mv, ZERO);
            mv.visitInsn(IAND);
            mv.visitJumpInsn(IFNE, noJump);
            break;
        case JEQ: // jump if Z != 0
            mv.visitVarInsn(ILOAD, LV_SR);
            pushConst(mv, ZERO);
            mv.visitInsn(IAND);
            mv.visitJumpInsn(IFEQ, noJump);
            break;
        case JNC: // jump if C == 0
            mv.visitVarInsn(ILOAD, LV_SR);
            pushConst(mv, CARRY);
            mv.visitInsn(IAND);
            mv.visitJumpInsn(IFNE, noJump);
            break;
        case JC: // jump if C != 0
            mv.visitVarInsn(ILOAD, LV_SR);
            pushConst(mv, CARRY);
            mv.visitInsn(IAND);
            mv.visitJumpInsn(IFEQ, noJump);
            break;
        case JN: // jump if N != 0
            mv.visitVarInsn(ILOAD, LV_SR);
            pushConst(mv, NEGATIVE);
            mv.visitInsn(IAND);
            mv.visitJumpInsn(IFEQ, noJump);
            break;
        case JGE: // jump if (N>0) == (V>0)
            emitJGE(mv, noJump);
            break;
        case JL: // jump if (N>0) != (V>0)
            emitJL(mv, noJump);
            break;
        }

        // Take the jump
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, PC);
        pushConst(mv, targetPC);
        mv.visitInsn(IASTORE);

        mv.visitLabel(noJump);
    }

    // JGE: (sr & N) > 0 == (sr & V) > 0 → skip if they differ
    private static void emitJGE(MethodVisitor mv, Label noJump) {
        // Compute (sr >> NEGATIVE_B) & 1 → N flag as 0 or 1
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, NEGATIVE); // 4 = 1 << 2
        mv.visitInsn(IAND);
        pushConst(mv, 2); // NEGATIVE_B
        mv.visitInsn(IUSHR);
        // Stack: N_bit (0 or 1)

        // Compute (sr >> OVERFLOW_B) & 1 → V flag as 0 or 1
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, OVERFLOW); // 256 = 1 << 8
        mv.visitInsn(IAND);
        pushConst(mv, 8); // OVERFLOW_B
        mv.visitInsn(IUSHR);
        // Stack: N_bit, V_bit

        // If N_bit != V_bit → don't jump
        mv.visitJumpInsn(IF_ICMPNE, noJump);
    }

    // JL: (sr & N) > 0 != (sr & V) > 0 → skip if they're equal
    private static void emitJL(MethodVisitor mv, Label noJump) {
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, NEGATIVE);
        mv.visitInsn(IAND);
        pushConst(mv, 2);
        mv.visitInsn(IUSHR);

        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, OVERFLOW);
        mv.visitInsn(IAND);
        pushConst(mv, 8);
        mv.visitInsn(IUSHR);

        mv.visitJumpInsn(IF_ICMPEQ, noJump);
    }

    // ---------------------------------------------------------------
    // Single-op instruction emitters (RRC, RRA, SWPB, SXT)
    // Preconditions: register-mode (ad == AM_REG), no ext word
    // ---------------------------------------------------------------

    private static void emitSingleOpInlined(MethodVisitor mv, DecodedInstruction di) {
        int dstReg = di.dstReg;
        int mask = di.accessMode.mask;
        int msb = di.accessMode.msb;

        // cycles += 1 (register-mode single-op)
        mv.visitVarInsn(LLOAD, LV_CYCLES);
        mv.visitLdcInsn(1L);
        mv.visitInsn(LADD);
        mv.visitVarInsn(LSTORE, LV_CYCLES);

        // dst = reg[dstReg] & mask
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        switch (di.operation) {
        case RRC:
            emitRrc(mv, dstReg, mask, msb);
            break;
        case RRA:
            emitRra(mv, dstReg, mask, msb);
            break;
        case SWPB:
            emitSwpb(mv, dstReg);
            break;
        case SXT:
            emitSxt(mv, dstReg, mask, msb);
            break;
        }
    }

    // RRC: rotate right through carry
    //   nxtCarry = (dst & 1) > 0 ? CARRY : 0
    //   dst = dst >> 1
    //   dst |= (sr & CARRY) > 0 ? msb : 0
    //   writeSRFlags((sr & ~(CARRY | OVERFLOW)) | nxtCarry)
    //   then Z/N update, writeback
    private static void emitRrc(MethodVisitor mv, int dstReg, int mask, int msb) {
        // Load SR
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // nxtCarry = (dst & 1) > 0 ? CARRY : 0 — store in LV_TMP
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(ICONST_1);
        mv.visitInsn(IAND);
        // CARRY == 1, so (dst & 1) already IS the carry value
        mv.visitVarInsn(ISTORE, LV_TMP);

        // dst = dst >> 1
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(ICONST_1);
        mv.visitInsn(IUSHR);
        mv.visitVarInsn(ISTORE, LV_DST);

        // if (sr & CARRY) != 0 → dst |= msb
        Label noCarryIn = new Label();
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, noCarryIn);
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, msb);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_DST);
        mv.visitLabel(noCarryIn);

        // dst &= mask
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr = (sr & ~(CARRY | OVERFLOW)) | nxtCarry
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(CARRY | OVERFLOW));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ILOAD, LV_TMP);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);

        // Z/N update and writeSR
        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        // reg[dstReg] = dst
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // RRA: rotate right arithmetic (sign-preserving shift right)
    //   nxtCarry = (dst & 1) > 0 ? CARRY : 0
    //   dst = (dst & msb) | (dst >> 1)
    //   writeSRFlags((sr & ~(CARRY | OVERFLOW)) | nxtCarry)
    //   then Z/N update, writeback
    private static void emitRra(MethodVisitor mv, int dstReg, int mask, int msb) {
        // Load SR
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // nxtCarry = (dst & 1)  (CARRY==1 so this is the carry value)
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(ICONST_1);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_TMP);

        // dst = (dst & msb) | (dst >> 1)
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(ICONST_1);
        mv.visitInsn(IUSHR);
        mv.visitInsn(IOR);
        // dst &= mask
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr = (sr & ~(CARRY | OVERFLOW)) | nxtCarry
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(CARRY | OVERFLOW));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ILOAD, LV_TMP);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // SWPB: swap bytes — no flag update
    //   dst = ((dst >> 8) & 0xff) + ((dst << 8) & 0xff00)
    private static void emitSwpb(MethodVisitor mv, int dstReg) {
        // ((dst >> 8) & 0xff)
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, 8);
        mv.visitInsn(IUSHR);
        pushConst(mv, 0xff);
        mv.visitInsn(IAND);

        // ((dst << 8) & 0xff00)
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, 8);
        mv.visitInsn(ISHL);
        pushConst(mv, 0xff00);
        mv.visitInsn(IAND);

        // combine
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_DST);

        // writeback — no flag update for SWPB
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // SXT: sign-extend byte to word
    //   dst = (dst & 0x80) > 0 ? dst | 0xfff00 : dst & 0x7f
    //   sr = (sr & ~(CARRY | OVERFLOW)) | (dst != 0 ? CARRY : 0)
    //   then Z/N update, writeSR, writeback
    private static void emitSxt(MethodVisitor mv, int dstReg, int mask, int msb) {
        // Load SR
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // if (dst & 0x80) > 0
        Label positive = new Label();
        Label done = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, 0x80);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, positive);
        // Negative: dst |= 0xfff00
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, 0xfff00);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_DST);
        mv.visitJumpInsn(GOTO, done);
        mv.visitLabel(positive);
        // Positive: dst &= 0x7f
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, 0x7f);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);
        mv.visitLabel(done);

        // dst &= mask
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr = (sr & ~(CARRY | OVERFLOW)) | (dst != 0 ? CARRY : 0)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(CARRY | OVERFLOW));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);
        Label noSxtCarry = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitJumpInsn(IFEQ, noSxtCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noSxtCarry);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // ---------------------------------------------------------------
    // Two-op instruction emitters
    // ---------------------------------------------------------------

    private static void emitTwoOpInlined(MethodVisitor mv, DecodedInstruction di) {
        int mask = di.accessMode.mask;
        int msb = di.accessMode.msb;
        int dstReg = di.dstReg;

        // Resolve source value
        int srcValue;
        boolean srcIsConst;
        if (di.srcIsCG) {
            srcValue = di.cgValue;
            srcIsConst = true;
        } else if (di.srcMode == AM_IND_AUTOINC && di.srcReg == PC) {
            // Immediate mode
            if (di.accessMode == AccessMode.BYTE) {
                srcValue = di.srcIndexWord & 0xff;
            } else {
                srcValue = di.srcIndexWord;
            }
            srcIsConst = true;
        } else {
            // Register source: reg[srcReg] & mask
            srcValue = 0;
            srcIsConst = false;
        }

        // Determine cycle cost
        int cycleCost;
        if (di.srcMode == AM_IND_AUTOINC && di.srcReg == PC) {
            cycleCost = 2; // immediate to register
        } else {
            cycleCost = 1; // register to register
        }

        // cycles += cycleCost
        mv.visitVarInsn(LLOAD, LV_CYCLES);
        mv.visitLdcInsn((long) cycleCost);
        mv.visitInsn(LADD);
        mv.visitVarInsn(LSTORE, LV_CYCLES);

        // Load source into LV_SRC
        if (srcIsConst) {
            pushConst(mv, srcValue);
            mv.visitVarInsn(ISTORE, LV_SRC);
        } else {
            mv.visitVarInsn(ALOAD, LV_REG);
            pushConst(mv, di.srcReg);
            mv.visitInsn(IALOAD);
            pushConst(mv, mask);
            mv.visitInsn(IAND);
            mv.visitVarInsn(ISTORE, LV_SRC);
        }

        // Emit operation-specific code
        switch (di.operation) {
        case MOV:
            emitMov(mv, di, dstReg, mask);
            break;
        case ADD:
            emitAdd(mv, dstReg, mask, msb);
            break;
        case SUB:
            emitSub(mv, dstReg, mask, msb);
            break;
        case ADDC:
            emitAddc(mv, dstReg, mask, msb);
            break;
        case SUBC:
            emitSubc(mv, dstReg, mask, msb);
            break;
        case CMP:
            emitCmp(mv, dstReg, mask, msb);
            break;
        case BIT:
            emitBit(mv, dstReg, mask, msb);
            break;
        case BIC:
            emitBic(mv, dstReg, mask);
            break;
        case BIS:
            emitBis(mv, dstReg, mask);
            break;
        case XOR:
            emitXor(mv, dstReg, mask, msb);
            break;
        case AND:
            emitAnd(mv, dstReg, mask, msb);
            break;
        case MSP_DADD:
            emitDadd(mv, dstReg, mask, msb);
            break;
        }
    }

    // MOV: reg[dst] = src & mask
    private static void emitMov(MethodVisitor mv, DecodedInstruction di, int dstReg, int mask) {
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_SRC);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitInsn(IASTORE);

        // Check for profiler on RET (instruction == 0x4130)
        if (di.instruction == MSP430Core.RETURN) {
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitFieldInsn(GETFIELD, CORE, "profiler", "L" + "se/sics/mspsim/core/Profiler;");
            Label noProfiler = new Label();
            mv.visitJumpInsn(IFNULL, noProfiler);
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitFieldInsn(GETFIELD, CORE, "profiler", "L" + "se/sics/mspsim/core/Profiler;");
            mv.visitVarInsn(ALOAD, LV_CORE);
            mv.visitFieldInsn(GETFIELD, CORE, "cpuCycles", "J");
            mv.visitMethodInsn(INVOKEINTERFACE, "se/sics/mspsim/core/Profiler",
                    "profileReturn", "(J)V", true);
            mv.visitLabel(noProfiler);
        }
    }

    // ADD: dst = (reg[dst] & mask) + src; flags
    private static void emitAdd(MethodVisitor mv, int dstReg, int mask, int msb) {
        // Load SR
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // dst = (reg[dstReg] & mask) + src
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitInsn(IADD);
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr &= ~(OVERFLOW | CARRY)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(OVERFLOW | CARRY));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);

        // if (dst > mask) sr |= CARRY
        Label noCarry = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, mask);
        mv.visitJumpInsn(IF_ICMPLE, noCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noCarry);

        // Overflow check: same sign operands, different sign result
        // signCheck = ((reg[dst] & mask) ^ src) & msb
        // if (signCheck == 0 && ((src ^ dst) & msb) != 0) sr |= OVERFLOW
        Label noOvf = new Label();
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFNE, noOvf); // signCheck != 0 → no overflow
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, noOvf); // (src ^ dst) & msb == 0 → no overflow
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, OVERFLOW);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noOvf);

        // dst &= mask
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // Update Z, N flags and write SR
        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        // reg[dstReg] = dst
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // SUB: implemented as add-with-complement: dst = origDst + (~src & mask) + 1
    private static void emitSub(MethodVisitor mv, int dstReg, int mask, int msb) {
        // Load SR
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // int origDst = reg[dstReg] & mask → LV_DST
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // int notSrc = (src ^ 0xffff) & mask → LV_TMP
        mv.visitVarInsn(ILOAD, LV_SRC);
        pushConst(mv, 0xffff);
        mv.visitInsn(IXOR);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_TMP);

        // result = origDst + notSrc + 1 → LV_SRC (reuse, no longer needed)
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitVarInsn(ILOAD, LV_TMP);
        mv.visitInsn(IADD);
        mv.visitInsn(ICONST_1);
        mv.visitInsn(IADD);
        // Stack: result (keep for later, also store)
        mv.visitInsn(DUP);
        mv.visitVarInsn(ISTORE, LV_SRC); // LV_SRC = result (raw, before mask)

        // sr &= ~(OVERFLOW | CARRY)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(OVERFLOW | CARRY));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);

        // if (result > mask) sr |= CARRY
        // Stack: result
        Label noCarry = new Label();
        pushConst(mv, mask);
        mv.visitJumpInsn(IF_ICMPLE, noCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noCarry);

        // Overflow: (origDst ^ notSrc) & msb == 0 && ((notSrc ^ result) & msb) != 0
        Label noOvf = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);  // origDst
        mv.visitVarInsn(ILOAD, LV_TMP);  // notSrc
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFNE, noOvf);
        mv.visitVarInsn(ILOAD, LV_TMP);  // notSrc
        mv.visitVarInsn(ILOAD, LV_SRC);  // result
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, noOvf);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, OVERFLOW);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noOvf);

        // dst = result & mask
        mv.visitVarInsn(ILOAD, LV_SRC);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // CMP: like SUB but don't write result
    private static void emitCmp(MethodVisitor mv, int dstReg, int mask, int msb) {
        // Load SR
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // dst = reg[dstReg] & mask
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr = (sr & ~(CARRY | OVERFLOW)) | (dst >= src ? CARRY : 0)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(CARRY | OVERFLOW));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);

        Label noCmpCarry = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitJumpInsn(IF_ICMPLT, noCmpCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noCmpCarry);

        // int tmp = dst - src
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitInsn(ISUB);
        // Stack: tmp

        // Overflow: if ((src ^ tmp) & msb) == 0 && ((src ^ dst) & msb) != 0) sr |= OVERFLOW
        mv.visitInsn(DUP);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        Label noCmpOvf = new Label();
        mv.visitJumpInsn(IFNE, noCmpOvf);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        Label noCmpOvf2 = new Label();
        mv.visitJumpInsn(IFEQ, noCmpOvf2);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, OVERFLOW);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noCmpOvf);
        mv.visitLabel(noCmpOvf2);

        // dst = tmp & mask (for Z/N check)
        // tmp is still on stack
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);
        // No write to register for CMP
    }

    // ADDC: dst = (reg[dst] & mask) + src + carry
    private static void emitAddc(MethodVisitor mv, int dstReg, int mask, int msb) {
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // int carry = (sr & CARRY) > 0 ? 1 : 0
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IAND);
        // Stack: carry_raw (0 or 1, since CARRY == 1)

        // dst = (reg[dstReg] & mask) + src + carry
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitInsn(IADD);
        mv.visitInsn(IADD); // + carry
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr &= ~(OVERFLOW | CARRY)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(OVERFLOW | CARRY));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);

        // if (dst > mask) sr |= CARRY
        Label noCarry = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, mask);
        mv.visitJumpInsn(IF_ICMPLE, noCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noCarry);

        // Overflow: ((reg[dst] & mask) ^ src) & msb == 0 && ((src ^ dst) & msb) != 0
        Label noOvf = new Label();
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFNE, noOvf);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, noOvf);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, OVERFLOW);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noOvf);

        // dst &= mask
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // SUBC: dst = origDst + (~src & mask) + carry
    private static void emitSubc(MethodVisitor mv, int dstReg, int mask, int msb) {
        // Load SR
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // int origDst = reg[dstReg] & mask → LV_DST
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // int notSrc = (src ^ 0xffff) & mask → LV_TMP
        mv.visitVarInsn(ILOAD, LV_SRC);
        pushConst(mv, 0xffff);
        mv.visitInsn(IXOR);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_TMP);

        // result = origDst + notSrc + (sr & CARRY) → LV_SRC
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitVarInsn(ILOAD, LV_TMP);
        mv.visitInsn(IADD);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IAND);
        mv.visitInsn(IADD);
        mv.visitInsn(DUP);
        mv.visitVarInsn(ISTORE, LV_SRC); // LV_SRC = result (raw, before mask)

        // sr &= ~(OVERFLOW | CARRY)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(OVERFLOW | CARRY));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);

        // if (result > mask) sr |= CARRY
        // Stack: result
        Label noCarry = new Label();
        pushConst(mv, mask);
        mv.visitJumpInsn(IF_ICMPLE, noCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noCarry);

        // Overflow: (origDst ^ notSrc) & msb == 0 && ((notSrc ^ result) & msb) != 0
        Label noOvf = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);  // origDst
        mv.visitVarInsn(ILOAD, LV_TMP);  // notSrc
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFNE, noOvf);
        mv.visitVarInsn(ILOAD, LV_TMP);  // notSrc
        mv.visitVarInsn(ILOAD, LV_SRC);  // result
        mv.visitInsn(IXOR);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, noOvf);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, OVERFLOW);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noOvf);

        // dst = result & mask
        mv.visitVarInsn(ILOAD, LV_SRC);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // BIT: dst = src & (reg[dst] & mask)
    private static void emitBit(MethodVisitor mv, int dstReg, int mask, int msb) {
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // dst = src & (reg[dstReg] & mask)
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr = (sr & ~(CARRY | OVERFLOW)) | (dst != 0 ? CARRY : 0)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(CARRY | OVERFLOW));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);
        Label noBitCarry = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitJumpInsn(IFEQ, noBitCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noBitCarry);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);
        // BIT doesn't write to register
    }

    // BIC: reg[dst] = (~src) & (reg[dst] & mask) & mask
    private static void emitBic(MethodVisitor mv, int dstReg, int mask) {
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_SRC);
        pushConst(mv, -1);
        mv.visitInsn(IXOR); // ~src
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitInsn(IAND);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitInsn(IASTORE);
    }

    // BIS: reg[dst] = (src | (reg[dst] & mask)) & mask
    private static void emitBis(MethodVisitor mv, int dstReg, int mask) {
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitInsn(IOR);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitInsn(IASTORE);
    }

    // XOR: dst = src ^ (reg[dst] & mask)
    private static void emitXor(MethodVisitor mv, int dstReg, int mask, int msb) {
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitInsn(IXOR);
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr &= ~(CARRY | OVERFLOW)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(CARRY | OVERFLOW));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);

        // Overflow: if (src & msb) != 0 && ((reg[dst] & mask) & msb) != 0 → sr |= OVERFLOW
        Label noXorOvf = new Label();
        mv.visitVarInsn(ILOAD, LV_SRC);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, noXorOvf);
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, noXorOvf);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, OVERFLOW);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noXorOvf);

        // dst &= mask
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // if (dst != 0) sr |= CARRY
        Label noXorCarry = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitJumpInsn(IFEQ, noXorCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noXorCarry);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // AND: dst = src & (reg[dst] & mask)
    private static void emitAnd(MethodVisitor mv, int dstReg, int mask, int msb) {
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        // sr &= ~(CARRY | OVERFLOW)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(CARRY | OVERFLOW));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);

        // if (dst != 0) sr |= CARRY
        Label noAndCarry = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitJumpInsn(IFEQ, noAndCarry);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(noAndCarry);

        // dst &= mask
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    // DADD: dst = (reg[dst] & mask) + src + carry; simplified (no BCD)
    private static void emitDadd(MethodVisitor mv, int dstReg, int mask, int msb) {
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, SR);
        mv.visitInsn(IALOAD);
        mv.visitVarInsn(ISTORE, LV_SR);

        // dst = (reg[dstReg] & mask) + src + ((sr & CARRY) > 0 ? 1 : 0)
        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitInsn(IALOAD);
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ILOAD, LV_SRC);
        mv.visitInsn(IADD);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, CARRY);
        mv.visitInsn(IAND);
        mv.visitInsn(IADD);
        // dst &= mask
        pushConst(mv, mask);
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_DST);

        emitUpdateZN(mv, mask, msb);
        emitWriteSR(mv);

        mv.visitVarInsn(ALOAD, LV_REG);
        pushConst(mv, dstReg);
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitInsn(IASTORE);
    }

    /**
     * Update Z and N flags in LV_SR based on LV_DST.
     * sr = (sr & ~(ZERO | NEGATIVE)) | ((dst == 0) ? ZERO : 0) | ((dst & msb) != 0 ? NEGATIVE : 0)
     */
    private static void emitUpdateZN(MethodVisitor mv, int mask, int msb) {
        // sr &= ~(ZERO | NEGATIVE)
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ~(ZERO | NEGATIVE));
        mv.visitInsn(IAND);
        mv.visitVarInsn(ISTORE, LV_SR);

        // if (dst == 0) sr |= ZERO
        Label notZero = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        mv.visitJumpInsn(IFNE, notZero);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, ZERO);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(notZero);

        // if ((dst & msb) != 0) sr |= NEGATIVE
        Label notNeg = new Label();
        mv.visitVarInsn(ILOAD, LV_DST);
        pushConst(mv, msb);
        mv.visitInsn(IAND);
        mv.visitJumpInsn(IFEQ, notNeg);
        mv.visitVarInsn(ILOAD, LV_SR);
        pushConst(mv, NEGATIVE);
        mv.visitInsn(IOR);
        mv.visitVarInsn(ISTORE, LV_SR);
        mv.visitLabel(notNeg);
    }

    /**
     * Write LV_SR to reg[SR] via core.writeSRFlags(sr).
     */
    private static void emitWriteSR(MethodVisitor mv) {
        mv.visitVarInsn(ALOAD, LV_CORE);
        mv.visitVarInsn(ILOAD, LV_SR);
        mv.visitMethodInsn(INVOKEVIRTUAL, CORE, "writeSRFlags", "(I)V", false);
    }

    /**
     * Emit fallback: core.executeDecoded(this.instructions[i])
     */
    private static void emitFallbackInstruction(MethodVisitor mv, String className,
            DecodedInstruction di, int instrPC, int instrIndex) {
        // Write back cycles before calling executeDecoded
        writeBackCycles(mv);

        // Set core.extWord for the instruction
        mv.visitVarInsn(ALOAD, LV_CORE);
        pushConst(mv, di.extWord);
        mv.visitFieldInsn(PUTFIELD, CORE, "extWord", "I");

        // core.executeDecoded(this.instructions[instrIndex])
        mv.visitVarInsn(ALOAD, LV_CORE);
        mv.visitVarInsn(ALOAD, LV_THIS);
        mv.visitFieldInsn(GETFIELD, className, "instructions", "[L" + DI + ";");
        pushConst(mv, instrIndex);
        mv.visitInsn(AALOAD);
        mv.visitMethodInsn(INVOKEVIRTUAL, CORE, "executeDecoded",
                "(L" + DI + ";)I", false);
        mv.visitInsn(POP); // discard return value

        // Reload cycles from core (executeDecoded may have changed it)
        mv.visitVarInsn(ALOAD, LV_CORE);
        mv.visitFieldInsn(GETFIELD, CORE, "cycles", "J");
        mv.visitVarInsn(LSTORE, LV_CYCLES);
    }

    private static void pushConst(MethodVisitor mv, int value) {
        if (value >= -1 && value <= 5) {
            mv.visitInsn(ICONST_0 + value);
        } else if (value >= Byte.MIN_VALUE && value <= Byte.MAX_VALUE) {
            mv.visitIntInsn(BIPUSH, value);
        } else if (value >= Short.MIN_VALUE && value <= Short.MAX_VALUE) {
            mv.visitIntInsn(SIPUSH, value);
        } else {
            mv.visitLdcInsn(value);
        }
    }
}
