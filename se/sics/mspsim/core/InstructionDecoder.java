package se.sics.mspsim.core;

import se.sics.mspsim.core.Memory.AccessMode;

/**
 * Stateless instruction decoder. Decodes raw MSP430 instruction bytes into
 * DecodedInstruction objects. This mirrors the decode logic in
 * MSP430Core.emulateOP() but produces an immutable result that can be cached.
 */
public final class InstructionDecoder implements MSP430Constants {

    /**
     * Decode the instruction at the given PC from memory.
     *
     * @param memory the memory array
     * @param pc     the program counter (address of first instruction byte)
     * @param isMSP430X true if the CPU supports MSP430X extensions
     * @return a fully decoded instruction
     */
    public static DecodedInstruction decode(int[] memory, int pc, boolean isMSP430X) {
        int startPC = pc;

        // Read the first instruction word
        int instruction = (memory[pc] & 0xff) | ((memory[pc + 1] & 0xff) << 8);

        // Extension word handling
        int extWord = 0;
        int ext3_0 = 0;
        int extSrc = 0;
        int extDst = 0;
        boolean extRepeatsInDstReg = false;
        boolean wordx20 = false;

        if ((instruction & 0xf800) == 0x1800) {
            extWord = instruction;
            ext3_0 = instruction & 0xf;
            int ext10_7 = (instruction >> 7) & 0xf;
            extSrc = ext10_7 << 16;
            extDst = ext3_0 << 16;
            pc += 2;
            extRepeatsInDstReg = (instruction & 0x80) == 0x80;
            wordx20 = (instruction & 0x40) == 0;
            instruction = (memory[pc] & 0xff) | ((memory[pc + 1] & 0xff) << 8);
        }

        int op = instruction >> 12;
        boolean word = (instruction & 0x40) == 0;
        AccessMode mode = wordx20 ? AccessMode.WORD20 : (word ? AccessMode.WORD : AccessMode.BYTE);

        // PC advances past the base instruction word
        pc += 2;

        switch (op) {
        case 0:
            return decodeMSP430X(memory, startPC, pc, instruction, extWord,
                    ext3_0, extSrc, extDst, extRepeatsInDstReg, wordx20, mode, isMSP430X);
        case 1:
            return decodeSingleOp(memory, startPC, pc, instruction, extWord,
                    ext3_0, extSrc, extDst, extRepeatsInDstReg, wordx20, mode);
        case 2:
        case 3:
            return decodeJump(startPC, pc, instruction);
        default:
            return decodeTwoOp(memory, startPC, pc, instruction, op, extWord,
                    ext3_0, extSrc, extDst, extRepeatsInDstReg, wordx20, mode, word);
        }
    }

    private static DecodedInstruction decodeMSP430X(int[] memory, int startPC, int pc,
            int instruction, int extWord, int ext3_0, int extSrc, int extDst,
            boolean extRepeatsInDstReg, boolean wordx20, AccessMode mode, boolean isMSP430X) {
        int msp430xOp = instruction & 0xf0f0;
        int srcData = (instruction & 0x0f00) >> 8;
        int dstData = instruction & 0x000f;

        // Check for RRXX instructions
        if (msp430xOp == RRXX_ADDR || msp430xOp == RRXX_WORD) {
            boolean rrword = (msp430xOp == RRXX_WORD);
            int count = ((instruction >> 10) & 0x03) + 1;
            int sizeInBytes = pc - startPC;
            return new DecodedInstruction(
                    DecodedInstruction.CAT_MSP430X, instruction, msp430xOp,
                    srcData, dstData, AM_REG, true,
                    rrword ? AccessMode.WORD : AccessMode.WORD20,
                    false, 0, -1, -1, 0, 0,
                    extWord, extSrc, extDst, false, ext3_0,
                    extRepeatsInDstReg, wordx20,
                    msp430xOp, rrword, count,
                    0, 0, 0, false,
                    sizeInBytes, sizeInBytes - (extWord != 0 ? 2 : 0));
        }

        // Determine if the instruction reads an index word after the instruction
        int srcIndexWord = -1;
        int extraBytes = 0;
        switch (msp430xOp) {
        case MOVA_ABS2REG:
        case MOVA_INDX2REG:
        case MOVA_REG2ABS:
        case MOVA_REG2INDX:
        case MOVA_IMM2REG:
        case ADDA_IMM:
        case CMPA_IMM:
        case SUBA_IMM:
            srcIndexWord = (memory[pc] & 0xff) | ((memory[pc + 1] & 0xff) << 8);
            extraBytes = 2;
            break;
        }

        int sizeInBytes = (pc - startPC) + extraBytes;
        return new DecodedInstruction(
                DecodedInstruction.CAT_MSP430X, instruction, msp430xOp,
                srcData, dstData, AM_REG, true,
                AccessMode.WORD20, false, 0,
                srcIndexWord, -1, 0, 0,
                extWord, extSrc, extDst, false, ext3_0,
                extRepeatsInDstReg, wordx20,
                msp430xOp, true, 0,
                0, 0, 0, false,
                sizeInBytes, sizeInBytes - (extWord != 0 ? 2 : 0));
    }

    private static DecodedInstruction decodeSingleOp(int[] memory, int startPC, int pc,
            int instruction, int extWord, int ext3_0, int extSrc, int extDst,
            boolean extRepeatsInDstReg, boolean wordx20, AccessMode mode) {
        int dstRegister = instruction & 0xf;

        // Check for CALLA/PUSHM/POPM
        int callaCheck = instruction & CALLA_MASK;
        if (callaCheck > RETI) {
            return decodeCALLA_PUSHM_POPM(memory, startPC, pc, instruction, callaCheck,
                    dstRegister, extWord, ext3_0, extSrc, extDst, extRepeatsInDstReg, wordx20);
        }

        // Standard single-op: RRC, SWPB, RRA, SXT, PUSH, CALL, RETI
        int ad = (instruction >> 4) & 3;
        int singleOp = instruction & 0xff80;

        // Determine dstRegMode and read index word if needed
        boolean dstRegMode;
        int dstIndexWord = -1;
        int extraBytes = 0;

        if ((dstRegister == CG1 && ad > AM_INDEX) || dstRegister == CG2) {
            dstRegMode = true;
        } else {
            switch (ad) {
            case AM_REG:
                dstRegMode = true;
                break;
            case AM_INDEX:
                dstRegMode = false;
                dstIndexWord = (memory[pc] & 0xff) | ((memory[pc + 1] & 0xff) << 8);
                extraBytes = 2;
                break;
            case AM_IND_REG:
                dstRegMode = false;
                break;
            case AM_IND_AUTOINC:
                dstRegMode = false;
                if (dstRegister == PC) {
                    // Immediate mode (PC autoincrement) - read the word
                    dstIndexWord = (memory[pc] & 0xff) | ((memory[pc + 1] & 0xff) << 8);
                    extraBytes = 2;
                }
                break;
            default:
                dstRegMode = true;
                break;
            }
        }

        int sizeInBytes = (pc - startPC) + extraBytes;
        return new DecodedInstruction(
                DecodedInstruction.CAT_SINGLE_OP, instruction, singleOp,
                -1, dstRegister, ad, dstRegMode,
                mode, false, 0,
                -1, dstIndexWord, 0, 0,
                extWord, extSrc, extDst,
                (extWord & EXTWORD_ZC) > 0, ext3_0,
                extRepeatsInDstReg, wordx20,
                0, false, 0,
                0, 0, 0, false,
                sizeInBytes, sizeInBytes - (extWord != 0 ? 2 : 0));
    }

    private static DecodedInstruction decodeCALLA_PUSHM_POPM(int[] memory, int startPC, int pc,
            int instruction, int callaOp, int dstRegister,
            int extWord, int ext3_0, int extSrc, int extDst,
            boolean extRepeatsInDstReg, boolean wordx20) {

        // Check for PUSHM/POPM first
        int pushPopCheck = callaOp & 0x1f00;
        if (pushPopCheck == PUSHM_A || pushPopCheck == PUSHM_W ||
            pushPopCheck == POPM_A || pushPopCheck == POPM_W) {
            int n = 1 + ((instruction >> 4) & 0x0f);
            int regNo = instruction & 0x0f;
            boolean isA = (pushPopCheck == PUSHM_A || pushPopCheck == POPM_A);
            int sizeInBytes = pc - startPC;
            return new DecodedInstruction(
                    DecodedInstruction.CAT_MSP430X_PUSHM_POPM, instruction, pushPopCheck,
                    -1, dstRegister, AM_REG, true,
                    AccessMode.WORD20, false, 0,
                    -1, -1, 0, 0,
                    extWord, extSrc, extDst, false, ext3_0,
                    extRepeatsInDstReg, wordx20,
                    0, false, 0,
                    callaOp, n, regNo, isA,
                    sizeInBytes, sizeInBytes - (extWord != 0 ? 2 : 0));
        }

        // CALLA variants
        int srcIndexWord = -1;
        int extraBytes = 0;

        switch (callaOp) {
        case CALLA_INDEX:
        case CALLA_IMM:
        case CALLA_ABS:
        case CALLA_EDE:
            srcIndexWord = (memory[pc] & 0xff) | ((memory[pc + 1] & 0xff) << 8);
            extraBytes = 2;
            break;
        }

        int sizeInBytes = (pc - startPC) + extraBytes;
        return new DecodedInstruction(
                DecodedInstruction.CAT_MSP430X_CALLA, instruction, callaOp,
                -1, dstRegister, AM_REG, true,
                AccessMode.WORD20, false, 0,
                srcIndexWord, -1, 0, 0,
                extWord, extSrc, extDst, false, ext3_0,
                extRepeatsInDstReg, wordx20,
                0, false, 0,
                callaOp, 0, 0, false,
                sizeInBytes, sizeInBytes - (extWord != 0 ? 2 : 0));
    }

    private static DecodedInstruction decodeJump(int startPC, int pc, int instruction) {
        int jmpOffset = instruction & 0x3ff;
        jmpOffset = (jmpOffset & 0x200) == 0 ?
                2 * jmpOffset : -(2 * (0x200 - (jmpOffset & 0x1ff)));
        int jmpCondition = instruction & 0xfc00;
        int sizeInBytes = pc - startPC;

        return new DecodedInstruction(
                DecodedInstruction.CAT_JUMP, instruction, instruction >> 12,
                -1, -1, 0, false,
                AccessMode.WORD, false, 0,
                -1, -1, jmpOffset, jmpCondition,
                0, 0, 0, false, 0, false, false,
                0, false, 0,
                0, 0, 0, false,
                sizeInBytes, sizeInBytes);
    }

    private static DecodedInstruction decodeTwoOp(int[] memory, int startPC, int pc,
            int instruction, int op, int extWord, int ext3_0, int extSrc, int extDst,
            boolean extRepeatsInDstReg, boolean wordx20, AccessMode mode, boolean word) {

        int dstRegister = instruction & 0xf;
        int srcRegister = (instruction >> 8) & 0xf;
        int as = (instruction >> 4) & 3;
        boolean dstRegMode = ((instruction >> 7) & 1) == 0;

        // Determine if source is a constant generator
        boolean srcIsCG = false;
        int cgValue = 0;
        if ((srcRegister == CG1 && as > AM_INDEX) || srcRegister == CG2) {
            srcIsCG = true;
            cgValue = CREG_VALUES[srcRegister - 2][as];
            cgValue &= mode.mask;
        }

        // Read source index/immediate word if needed
        int srcIndexWord = -1;
        int srcExtraBytes = 0;
        if (!srcIsCG) {
            switch (as) {
            case AM_INDEX:
                srcIndexWord = (memory[pc] & 0xff) | ((memory[pc + 1] & 0xff) << 8);
                srcExtraBytes = 2;
                break;
            case AM_IND_AUTOINC:
                if (srcRegister == PC) {
                    // Immediate mode
                    srcIndexWord = (memory[pc] & 0xff) | ((memory[pc + 1] & 0xff) << 8);
                    srcExtraBytes = 2;
                }
                break;
            }
        }

        // Read destination index word if needed
        int dstIndexWord = -1;
        int dstExtraBytes = 0;
        if (!dstRegMode) {
            // Destination always uses indexed mode (ad = 1)
            dstIndexWord = (memory[pc + srcExtraBytes] & 0xff) | ((memory[pc + srcExtraBytes + 1] & 0xff) << 8);
            dstExtraBytes = 2;
        }

        int totalExtra = srcExtraBytes + dstExtraBytes;
        int sizeInBytes = (pc - startPC) + totalExtra;

        return new DecodedInstruction(
                DecodedInstruction.CAT_TWO_OP, instruction, op,
                srcRegister, dstRegister, as, dstRegMode,
                mode, srcIsCG, cgValue,
                srcIndexWord, dstIndexWord,
                0, 0,
                extWord, extSrc, extDst,
                (extWord & EXTWORD_ZC) > 0, ext3_0,
                extRepeatsInDstReg, wordx20,
                0, false, 0,
                0, 0, 0, false,
                sizeInBytes, sizeInBytes - (extWord != 0 ? 2 : 0));
    }
}
