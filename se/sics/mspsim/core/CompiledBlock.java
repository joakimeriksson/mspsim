package se.sics.mspsim.core;

/**
 * Interface for JIT-compiled basic blocks. A compiled block executes
 * a sequence of MSP430 instructions as native JVM bytecode, eliminating
 * interpretation overhead.
 *
 * Return values from execute():
 *   > 0 : number of instructions executed (normal completion)
 *     0 : could not execute (e.g., register monitors active), caller should interpret
 *    -1 : cpuOff was set during execution
 *    -2 : isStopping was set during execution
 */
public interface CompiledBlock {
    int execute(MSP430Core core);
}
