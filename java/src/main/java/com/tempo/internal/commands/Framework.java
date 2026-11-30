package com.tempo.internal.commands;

import java.util.function.Consumer;

/** Command construction and scheduler ownership for one robot command framework. */
public interface Framework {
    boolean accepts(Object command);
    boolean acceptsRequirement(Object requirement);
    Lifecycle wrap(Object command);
    Object export(Lifecycle command);
    void schedule(Lifecycle command);
    void cancel(Lifecycle command);
    boolean isScheduled(Lifecycle command);
    Lifecycle requiring(Object requirement);
    Lifecycle defaultCommand(Object requirement);
    String requirementName(Object requirement);
    Object identity();
    void onCommandEnd(Consumer<Lifecycle> action);
    void onCommandInitialize(Consumer<Lifecycle> action);
    void onLoopStart(Runnable action);
    Lifecycle group(Lifecycles.Group kind, Lifecycle[] members);
    default boolean available() { return true; }
    default void pollDirect() {}
    default <C> Lifecycle coroutine(String name, com.tempo.CoroutineBody<C> body, Object[] requirements) {
        throw new IllegalArgumentException("[Tempo] Tempo.coroutine needs Commands v3");
    }
    default boolean supportsRecoveryTails() { return true; }
    /** whether the code calling now runs inside {@code command}, so canceling it never returns. */
    default boolean runsCaller(Lifecycle command) { return false; }
    /** whether {@code command} runs as the child of another command the scheduler holds. */
    default boolean hasParent(Lifecycle command) { return false; }
    default boolean blocks(Lifecycle running, Lifecycle incoming) {
        return running.getInterruptionBehavior() == Lifecycle.Interruption.CANCEL_INCOMING;
    }
}
