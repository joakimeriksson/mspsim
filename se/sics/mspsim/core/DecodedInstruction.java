package se.sics.mspsim.core;

import se.sics.mspsim.core.Memory.AccessMode;

/**
 * Immutable pre-decoded MSP430 instruction. All fields extracted from the raw
 * instruction word(s) at decode time so that execution doesn't need to
 * re-decode.
 */
public final class DecodedInstruction implements MSP430Constants {

    // Instruction categories
    public static final int CAT_TWO_OP = 0;
    public static final int CAT_SINGLE_OP = 1;
    public static final int CAT_JUMP = 2;
    public static final int CAT_MSP430X = 3;
    public static final int CAT_MSP430X_CALLA = 4;
    public static final int CAT_MSP430X_PUSHM_POPM = 5;

    // The category of this instruction
    public final int category;

    // The raw instruction word (after extension word if any)
    public final int instruction;

    // The operation code: for two-op this is MOV/ADD/etc (4-15),
    // for single-op this is RRC/SWPB/etc (masked), for jump the full opcode
    public final int operation;

    // Source and destination registers (0-15)
    public final int srcReg;
    public final int dstReg;

    // Addressing modes
    public final int srcMode;      // AM_REG, AM_INDEX, AM_IND_REG, AM_IND_AUTOINC
    public final boolean dstRegMode; // true = register, false = indexed/absolute

    // Access mode (BYTE/WORD/WORD20)
    public final AccessMode accessMode;

    // Constant generator: if true, src comes from CG, value in cgValue
    public final boolean srcIsCG;
    public final int cgValue;

    // Pre-read index/immediate words from memory following the instruction
    public final int srcIndexWord;   // -1 if not applicable
    public final int dstIndexWord;   // -1 if not applicable

    // Jump offset: pre-sign-extended and doubled
    public final int jmpOffset;
    // Jump condition (masked upper bits of instruction)
    public final int jmpCondition;

    // MSP430X extension word fields
    public final int extWord;
    public final int extSrc;      // extSrc << 16 bits for 20-bit addressing
    public final int extDst;      // extDst << 16 bits for 20-bit addressing
    public final boolean extZeroCarry;
    public final int extRepeatCount;   // ext3_0 raw value
    public final boolean extRepeatsInDstReg;
    public final boolean wordx20;

    // MSP430X sub-operation (for case 0 instructions)
    public final int msp430xOp;
    // For MSP430X RRXX: rrword flag and count
    public final boolean rrword;
    public final int rrCount;

    // For CALLA: the subtype
    public final int callaOp;

    // For PUSHM/POPM: n (count) and starting register
    public final int pushmPopmN;
    public final int pushmPopmReg;
    public final boolean pushmPopmIsA; // true = WORD20 mode, false = WORD

    // Size in bytes of the full instruction (including extension word and index words)
    public final int sizeInBytes;

    // How many bytes to advance PC past the base instruction word (always >= 2)
    // This does NOT include the extension word advance (which is handled separately)
    public final int pcAdvance;

    DecodedInstruction(int category, int instruction, int operation,
                       int srcReg, int dstReg, int srcMode, boolean dstRegMode,
                       AccessMode accessMode, boolean srcIsCG, int cgValue,
                       int srcIndexWord, int dstIndexWord,
                       int jmpOffset, int jmpCondition,
                       int extWord, int extSrc, int extDst,
                       boolean extZeroCarry, int extRepeatCount,
                       boolean extRepeatsInDstReg, boolean wordx20,
                       int msp430xOp, boolean rrword, int rrCount,
                       int callaOp, int pushmPopmN, int pushmPopmReg,
                       boolean pushmPopmIsA,
                       int sizeInBytes, int pcAdvance) {
        this.category = category;
        this.instruction = instruction;
        this.operation = operation;
        this.srcReg = srcReg;
        this.dstReg = dstReg;
        this.srcMode = srcMode;
        this.dstRegMode = dstRegMode;
        this.accessMode = accessMode;
        this.srcIsCG = srcIsCG;
        this.cgValue = cgValue;
        this.srcIndexWord = srcIndexWord;
        this.dstIndexWord = dstIndexWord;
        this.jmpOffset = jmpOffset;
        this.jmpCondition = jmpCondition;
        this.extWord = extWord;
        this.extSrc = extSrc;
        this.extDst = extDst;
        this.extZeroCarry = extZeroCarry;
        this.extRepeatCount = extRepeatCount;
        this.extRepeatsInDstReg = extRepeatsInDstReg;
        this.wordx20 = wordx20;
        this.msp430xOp = msp430xOp;
        this.rrword = rrword;
        this.rrCount = rrCount;
        this.callaOp = callaOp;
        this.pushmPopmN = pushmPopmN;
        this.pushmPopmReg = pushmPopmReg;
        this.pushmPopmIsA = pushmPopmIsA;
        this.sizeInBytes = sizeInBytes;
        this.pcAdvance = pcAdvance;
    }
}
