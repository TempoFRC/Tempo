package com.tempo.internal;

import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Objects;

/**
 * internal prepare/validate/commit coordinator for Composer and Setlist definition graphs.
 *
 * <p>all allocation and validation occurs before {@link #commit()}. The commit body is limited
 * to dense-array traversal and direct field assignment so publication cannot fail halfway
 * through a graph.
 */
public final class FreezeTransaction {
    /** one monitor serializes authoring publication across complete composed graphs. */
    public static final Object MONITOR = new Object();

    public static final int AUTHORING = 0;
    public static final int FROZEN = 1;

    private static final Object VISITING = new Object();

    /**
     * what an owner does when a freeze a step ahead of a pick made of it is dropped
     * ({@link FreezeAhead}): {@code restore} gives back the authoring the freeze closed, under
     * {@link #MONITOR}; {@code undone} drops what was built from the freeze, after it.
     */
    public static final class Hooks {
        public volatile Runnable restore = () -> {};
        public volatile Runnable undone = () -> {};
    }

    /** shared mutable publication state owned by exactly one Composer. */
    public static final class ComposerAuthorState {
        public final long definitionIdentity;
        public volatile Object definition;
        public volatile int lifecycle = AUTHORING;
        public final Hooks hooks = new Hooks();

        public ComposerAuthorState(long definitionIdentity) {
            this.definitionIdentity = definitionIdentity;
        }
    }

    /** shared mutable publication state owned by exactly one Setlist. */
    public static final class SetlistAuthorState {
        public volatile Object definition;
        public volatile int lifecycle = AUTHORING;
        public final Hooks hooks = new Hooks();
    }

    /** Concrete, prevalidated Composer publication entry. */
    public static final class PreparedComposerParticipant {
        public final ComposerAuthorState authorState;
        public final Object definition;

        private PreparedComposerParticipant(ComposerAuthorState authorState, Object definition) {
            this.authorState = Objects.requireNonNull(authorState, "authorState");
            this.definition = Objects.requireNonNull(definition, "definition");
        }
    }

    /** Concrete, prevalidated Setlist publication entry. */
    public static final class PreparedSetlistParticipant {
        public final SetlistAuthorState authorState;
        public final Object definition;

        private PreparedSetlistParticipant(SetlistAuthorState authorState, Object definition) {
            this.authorState = Objects.requireNonNull(authorState, "authorState");
            this.definition = Objects.requireNonNull(definition, "definition");
        }
    }

    private final IdentityHashMap<ComposerAuthorState, Object> composerDefinitions =
        new IdentityHashMap<>();
    private final IdentityHashMap<SetlistAuthorState, Object> setlistDefinitions =
        new IdentityHashMap<>();
    private final List<PreparedComposerParticipant> composerOrder = new ArrayList<>();
    private final List<PreparedSetlistParticipant> setlistOrder = new ArrayList<>();

    private PreparedComposerParticipant[] composerParticipants =
        new PreparedComposerParticipant[0];
    private PreparedSetlistParticipant[] setlistParticipants =
        new PreparedSetlistParticipant[0];
    private boolean sealed;

    /** return an already-published or transaction-local Composer definition, if one exists. */
    public Object composerDefinition(ComposerAuthorState authorState) {
        Objects.requireNonNull(authorState, "authorState");
        if (authorState.definition != null) {
            return authorState.definition;
        }
        return composerDefinitions.get(authorState);
    }

    /** add one identity-deduplicated Composer candidate in first-authored traversal order. */
    public void prepareComposer(ComposerAuthorState authorState, Object definition) {
        requireOpen();
        Objects.requireNonNull(authorState, "authorState");
        Objects.requireNonNull(definition, "definition");
        if (authorState.definition != null || composerDefinitions.containsKey(authorState)) {
            throw new IllegalStateException("Composer was prepared more than once");
        }
        composerDefinitions.put(authorState, definition);
        composerOrder.add(new PreparedComposerParticipant(authorState, definition));
    }

    /**
     * enter Setlist preparation. Returns an already prepared definition, or {@code null} when the
     * caller owns first preparation. Encountering VISITING is a cycle.
     */
    public Object enterSetlist(SetlistAuthorState authorState) {
        requireOpen();
        Objects.requireNonNull(authorState, "authorState");
        if (authorState.definition != null) {
            return authorState.definition;
        }
        Object candidate = setlistDefinitions.get(authorState);
        if (candidate == VISITING) {
            throw new IllegalStateException("cyclic Setlist nesting is not allowed");
        }
        if (candidate != null) {
            return candidate;
        }
        setlistDefinitions.put(authorState, VISITING);
        return null;
    }

    /** finish first preparation of a Setlist candidate. */
    public void prepareSetlist(SetlistAuthorState authorState, Object definition) {
        requireOpen();
        Objects.requireNonNull(authorState, "authorState");
        Objects.requireNonNull(definition, "definition");
        if (setlistDefinitions.get(authorState) != VISITING) {
            throw new IllegalStateException("Setlist preparation was not active");
        }
        setlistDefinitions.put(authorState, definition);
        setlistOrder.add(new PreparedSetlistParticipant(authorState, definition));
    }

    /** validate and materialize stable dense participant arrays before publication. */
    public void seal() {
        requireOpen();
        for (Object value : setlistDefinitions.values()) {
            if (value == VISITING) {
                throw new IllegalStateException("unfinished Setlist preparation");
            }
        }
        PreparedComposerParticipant[] composers = composerOrder.toArray(
            new PreparedComposerParticipant[composerOrder.size()]);
        PreparedSetlistParticipant[] setlists = setlistOrder.toArray(
            new PreparedSetlistParticipant[setlistOrder.size()]);
        for (int i = 0; i < composers.length; i++) {
            Objects.requireNonNull(composers[i], "composer participant");
            Objects.requireNonNull(composers[i].authorState, "composer authorState");
            Objects.requireNonNull(composers[i].definition, "composer definition");
        }
        for (int i = 0; i < setlists.length; i++) {
            Objects.requireNonNull(setlists[i], "setlist participant");
            Objects.requireNonNull(setlists[i].authorState, "setlist authorState");
            Objects.requireNonNull(setlists[i].definition, "setlist definition");
        }
        composerParticipants = composers;
        setlistParticipants = setlists;
        sealed = true;
    }

    /** Publish every prepared participant. This body must remain assignment-only and non-throwing. */
    public void commit() {
        for (int composerIndex = 0; composerIndex < composerParticipants.length; composerIndex++) {
            PreparedComposerParticipant participant = composerParticipants[composerIndex];
            participant.authorState.definition = participant.definition;
            participant.authorState.lifecycle = FROZEN;
        }
        for (int setlistIndex = 0; setlistIndex < setlistParticipants.length; setlistIndex++) {
            PreparedSetlistParticipant participant = setlistParticipants[setlistIndex];
            participant.authorState.definition = participant.definition;
            participant.authorState.lifecycle = FROZEN;
        }
    }

    /**
     * after {@link #seal()} and before {@link #commit()}: a freeze a step ahead of a pick makes
     * stays the step's ({@link FreezeAhead}).
     */
    public void committing() {
        List<Object> frozen = new ArrayList<>();
        for (PreparedComposerParticipant participant : composerParticipants) {
            frozen.add(participant.authorState);
        }
        for (PreparedSetlistParticipant participant : setlistParticipants) {
            frozen.add(participant.authorState);
        }
        FreezeAhead.committing(frozen);
    }

    private void requireOpen() {
        if (sealed) {
            throw new IllegalStateException("freeze transaction is already sealed");
        }
    }
}
