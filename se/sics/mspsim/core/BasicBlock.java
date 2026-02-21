package se.sics.mspsim.core;

/**
 * A basic block: a straight-line sequence of decoded instructions ending at
 * a branch, call, return, RETI, write to PC, or write to SR.
 */
public final class BasicBlock {

    public static final int MAX_BLOCK_SIZE = 32;

    /** PC address of the first instruction in this block */
    public final int startPC;

    /** The decoded instructions in execution order */
    public final DecodedInstruction[] instructions;

    /** The PC addresses for each instruction */
    public final int[] pcAddresses;

    /** Number of instructions in this block */
    public final int length;

    BasicBlock(int startPC, DecodedInstruction[] instructions, int[] pcAddresses, int length) {
        this.startPC = startPC;
        this.instructions = instructions;
        this.pcAddresses = pcAddresses;
        this.length = length;
    }
}
