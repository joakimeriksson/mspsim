# MSPSim CPU Emulation Performance Improvements

## Summary

This work improves MSPSim's MSP430 CPU emulation speed by up to **2.9x on
real-world firmware** through a series of optimizations to the instruction
execution pipeline. All changes are backward-compatible: the emulator
produces identical cycle counts, flag computations, and peripheral
interactions. The optimizations benefit any MSPSim deployment, including
COOJA network simulations where MSPSim is the bottleneck for large-scale
Contiki-NG experiments.

## Performance Results

Measured on Apple M1 (aarch64), Java 24, 10M emulated instructions per
benchmark iteration:

| Benchmark              | Original | Optimized | Speedup |
|------------------------|----------|-----------|---------|
| register-alu           | 140 MIPS |  209 MIPS | 1.49x   |
| memory-load-store      | 142 MIPS |  207 MIPS | 1.46x   |
| branch-heavy           | 141 MIPS |  206 MIPS | 1.46x   |
| call-return            | 139 MIPS |  214 MIPS | 1.54x   |
| byte-mode              | 125 MIPS |  220 MIPS | 1.76x   |
| indexed-addressing     | 122 MIPS |  211 MIPS | 1.73x   |
| msp430x-extended       | 141 MIPS |  216 MIPS | 1.53x   |
| **firmware: blink.sky**        | **38.9 MIPS** | **107 MIPS** | **2.75x** |
| **firmware: energest-demo.sky** | **38.8 MIPS** | **111 MIPS** | **2.86x** |
| firmware: timertest.sky | 22.7 MIPS |  29.0 MIPS | 1.28x   |

Micro-benchmarks exercise specific instruction patterns in tight loops.
Firmware benchmarks run actual Contiki-NG binaries including full peripheral
interaction (timers, UART, radio), representing real COOJA simulation
workloads. The timertest benchmark is dominated by peripheral I/O and timer
interrupt processing, which limits the CPU-side speedup.

## Architecture Overview

The original MSPSim CPU core (`emulateOP`) decodes and executes each
instruction from raw memory on every invocation: fetch two bytes, decode
the opcode format, resolve addressing modes, read operands, perform the
ALU operation, compute flags, and write back the result. This is simple
and correct but leaves significant performance on the table because the
JVM re-does all the decoding work every time an instruction executes.

The optimized architecture has three execution tiers:

```
Tier 1: Interpreted (fallback)
  emulateOP() — original decode-from-memory path, used for
  single-stepping, debugging, breakpoints, and trace mode.

Tier 2: Pre-decoded basic blocks
  Instructions are decoded once into DecodedInstruction objects and
  cached. Basic blocks (sequences ending at branches/calls/returns)
  are identified and cached. A fast-path executor runs entire blocks
  with minimal per-instruction overhead.

Tier 3: JIT-compiled blocks
  Hot basic blocks (executed >100 times) are compiled into JVM
  bytecode using the ASM library. The generated code directly
  manipulates the register file and cycle counter as JVM local
  variables, eliminating all interpretation overhead.
```

The tier selection is automatic and transparent. Debug features
(breakpoints, register monitors, instruction tracing) remain fully
functional — they simply prevent the use of higher tiers, falling back
to interpreted execution.

## Optimization Details

### Pre-decoded Instruction Cache

Each MSP430 instruction is decoded once and stored as an immutable
`DecodedInstruction` object in a cache indexed by PC. The decoded form
captures: category (two-op, single-op, jump, MSP430X), operation code,
source/destination registers, addressing modes, access mode (byte/word),
constant generator values, index words, and instruction size. Subsequent
executions skip all bit-field extraction and addressing mode resolution.

**New files:** `DecodedInstruction.java`, `InstructionDecoder.java`

### Basic Block Execution

Consecutive instructions are grouped into `BasicBlock` objects (up to 32
instructions, terminated by branches, calls, returns, or RETI). The
`stepInstructionsFast()` method executes entire blocks at once when no
debug features are active, avoiding per-instruction checks for
breakpoints, profiling, and instruction counting.

**New file:** `BasicBlock.java`

### Fast-path Specializations

The most common instruction pattern — register-to-register two-operand
ALU (MOV, ADD, SUB, CMP, AND, XOR, etc.) — gets a dedicated executor
(`executeTwoOpRegDirect`) that avoids the general-purpose addressing mode
resolution. A fast SR write path (`writeSRFlags`) skips low-power mode
checks when only flag bits change. A `hasAnyRegisterMonitor` flag allows
the fast path to bypass register monitor checks entirely when no monitors
are registered (the common case).

### JIT Compilation (ASM Bytecode Generation)

Basic blocks that execute more than 100 times are compiled into JVM
classes implementing the `CompiledBlock` interface. The generated
`execute(MSP430Core)` method contains JVM bytecode that:

- Caches the register file (`core.reg[]`) and cycle counter
  (`core.cycles`) in JVM local variables for fast access
- Inlines register-to-register ALU operations including full flag
  computation (carry, zero, negative, overflow)
- Inlines immediate-to-register operations with compile-time constant
  source values
- Inlines jump condition evaluation against cached flag state
- Inlines single-operand instructions (RRC, RRA, SWPB, SXT)
- Falls back to the interpreted `executeDecoded()` for complex
  instructions (memory-operand addressing, PUSH, CALL, RETI, MSP430X)
- Handles event processing, CPU-off detection, and stopping conditions

The JIT threshold is configurable via `-Dmspsim.jit.threshold=N`
(default 100). Blocks where no instructions can be inlined are not
compiled, avoiding overhead for peripheral-heavy code.

**New files:** `BlockCompiler.java`, `CompiledBlock.java`,
`BlockClassLoader.java`
**Dependency:** `lib/asm-9.7.1.jar` (ASM bytecode generation library)

### Cache Invalidation

All caches (decoded instructions, basic blocks, compiled blocks) are
invalidated on memory writes. The invalidation clears the target address
plus neighbors to handle multi-word instructions. A full cache clear
occurs on CPU reset. Self-modifying code and firmware loading are handled
correctly.

## Test Infrastructure

The changes include a comprehensive test suite:

- **CorrectnessTests** (70 tests): validates instruction behavior, flag
  computation, cycle counting, memory operations, and MSP430X
  instructions. Tests run against both the interpreted and JIT paths
  (with `-Dmspsim.jit.threshold=1` to force compilation of every block).
  Includes two firmware integration tests (`cputest.sky`,
  `timertest.sky`) that run actual Contiki-NG binaries to completion.

- **PerformanceBenchmark** (7 micro-benchmarks + 4 firmware benchmarks):
  constructs MSP430 machine code in memory for targeted instruction
  pattern testing, and runs real firmware binaries for end-to-end
  measurement.

## Files Changed

### Modified
| File | Description |
|------|-------------|
| `MSP430Core.java` | Added instruction cache, basic block cache, JIT cache, fast-path executors, `executeDecoded()`, `runBlock()`, cache invalidation |
| `MSP430.java` | Added `stepInstructionsFast()` for block-based execution with JIT dispatch |
| `build.xml` | Added ASM library to classpath |

### New
| File | Lines | Description |
|------|-------|-------------|
| `DecodedInstruction.java` | 127 | Immutable decoded instruction representation |
| `InstructionDecoder.java` | 319 | Stateless instruction decoder: memory bytes to DecodedInstruction |
| `BasicBlock.java` | 29 | Basic block: array of decoded instructions with PC addresses |
| `BlockCompiler.java` | 1475 | JIT compiler: basic block to JVM bytecode via ASM |
| `CompiledBlock.java` | 16 | Interface for JIT-compiled blocks |
| `BlockClassLoader.java` | 17 | ClassLoader for JIT-generated classes |
| `CorrectnessTests.java` | 1234 | 70 correctness tests |
| `PerformanceBenchmark.java` | 1044 | Performance benchmark suite |
| `asm-9.7.1.jar` | — | ASM bytecode generation library |

## Compatibility

- **Java version:** Requires Java 11+ (uses ASM with `V11` class version)
- **API compatibility:** All public APIs preserved. Internal method
  visibility changes (5 methods made public) do not affect external code.
- **Behavioral compatibility:** Identical cycle counts, flag values, and
  memory access patterns. Verified by 70 correctness tests running under
  both interpreted and JIT execution.
- **Debug compatibility:** Breakpoints, register monitors, instruction
  tracing, and profiling continue to work by falling back to interpreted
  execution when active.
