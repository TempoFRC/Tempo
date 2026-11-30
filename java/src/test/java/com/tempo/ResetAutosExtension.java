package com.tempo;

import org.junit.jupiter.api.extension.AfterEachCallback;
import org.junit.jupiter.api.extension.BeforeEachCallback;
import org.junit.jupiter.api.extension.ExtensionContext;

/**
 * clears the auto registry around every test, so autos one test names never collide with the
 * next test's. Registered for every suite through META-INF/services and
 * junit.jupiter.extensions.autodetection.enabled.
 */
public final class ResetAutosExtension implements BeforeEachCallback, AfterEachCallback {
    @Override
    public void beforeEach(ExtensionContext context) {
        TempoAutos.resetForTesting();
    }

    @Override
    public void afterEach(ExtensionContext context) {
        TempoAutos.resetForTesting();
    }
}
