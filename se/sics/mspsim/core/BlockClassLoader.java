package se.sics.mspsim.core;

/**
 * Custom ClassLoader for JIT-compiled basic block classes.
 * Defines classes in the se.sics.mspsim.core package so they can access
 * package-private fields and methods of MSP430Core.
 */
final class BlockClassLoader extends ClassLoader {

    BlockClassLoader(ClassLoader parent) {
        super(parent);
    }

    Class<?> defineClass(String name, byte[] bytecode) {
        return defineClass(name, bytecode, 0, bytecode.length);
    }
}
