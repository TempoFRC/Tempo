package com.tempo.internal;

import com.sun.jna.Function;

/**
 * The core's test-only plan gate ({@code tempo_test_plan_gate_v1}) on the calling thread's
 * planning jobs. While it is closed, each job the thread submits waits in the gate, holding no
 * worker, until it is released; another thread's jobs are never held. A test that ticks a route
 * on one thread lands each worker plan at a tick of its choosing with it.
 */
public final class TestPlanGate {
    private static final int CLOSE = 0;
    private static final int HELD = 1;
    private static final int RELEASE = 2;
    private static final int REMOVE = 3;

    private TestPlanGate() {}

    private static int call(int op) {
        Function gate = NativeLoader.nativeLibrary().getFunction("tempo_test_plan_gate_v1");
        return gate.invokeInt(new Object[] {op});
    }

    /** Hold every planning job this thread submits from here. */
    public static void close() {
        call(CLOSE);
    }

    /** How many jobs the gate has held whose results have not landed. */
    public static int held() {
        return call(HELD);
    }

    /**
     * Open the gate, hand its jobs to the workers and wait until every one has landed: false if
     * ten seconds pass first.
     */
    public static boolean release() {
        return call(RELEASE) == 0;
    }

    /** Remove the gate; any job it still holds goes to the workers. */
    public static void remove() {
        call(REMOVE);
    }
}
