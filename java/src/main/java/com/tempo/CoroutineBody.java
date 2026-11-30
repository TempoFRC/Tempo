package com.tempo;

/** A Commands v3 coroutine body, authored with an explicit coroutine parameter type. */
@FunctionalInterface
public interface CoroutineBody<C> {
    void run(C coroutine);
}
