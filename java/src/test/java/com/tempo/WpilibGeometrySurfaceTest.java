package com.tempo;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.IOException;
import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.lang.reflect.RecordComponent;
import java.net.URISyntaxException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.TreeSet;
import java.util.jar.JarEntry;
import java.util.jar.JarFile;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

/**
 * the public Java API takes and returns WPILib geometry only. Tempo's own pose, point
 * and speeds types are internal, and no public signature names them.
 *
 * <p>the banned names come from {@code tests/fixtures/api/wpilibGeometry.json}, which the
 * Python and C++ surface tests and the API snapshot extractor read too.
 * Two checks run: one over the tracked snapshot {@code tests/fixtures/api/java.txt}, and
 * one over every public class compiled into the library, so a leak fails before the
 * snapshot is regenerated.
 */
class WpilibGeometrySurfaceTest {

    private static final Path FIXTURE = Path.of("..", "tests/fixtures/api/wpilibGeometry.json");
    private static final Path SNAPSHOT = Path.of("..", "tests/fixtures/api/java.txt");

    private record Rule(List<Pattern> names, List<String> allowedQualifiers,
            List<String> exemptPrefixes) {

        boolean violates(String line) {
            for (String prefix : exemptPrefixes) {
                if (line.startsWith(prefix)) {
                    return false;
                }
            }
            for (Pattern name : names) {
                Matcher m = name.matcher(line);
                while (m.find()) {
                    String before = line.substring(0, m.start());
                    if (allowedQualifiers.stream().noneMatch(before::endsWith)) {
                        return true;
                    }
                }
            }
            return false;
        }
    }

    private static Rule rule() throws IOException {
        JsonObject java = JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject()
            .getAsJsonObject("bannedPublicTypes").getAsJsonObject("java");
        List<Pattern> names = new ArrayList<>();
        for (var name : java.getAsJsonArray("names")) {
            names.add(Pattern.compile(
                "(?<![A-Za-z0-9_])" + Pattern.quote(name.getAsString()) + "(?![A-Za-z0-9_])"));
        }
        return new Rule(names, strings(java.getAsJsonArray("allowedQualifiers")),
            strings(java.getAsJsonArray("exemptPrefixes")));
    }

    private static List<String> strings(JsonArray array) {
        List<String> out = new ArrayList<>();
        array.forEach(e -> out.add(e.getAsString()));
        return out;
    }

    @Test
    void snapshotNamesNoTempoGeometry() throws IOException {
        Rule rule = rule();
        List<String> bad = Files.readAllLines(SNAPSHOT).stream().filter(rule::violates).toList();
        assertTrue(bad.isEmpty(),
            () -> "public Java lines name a Tempo geometry type:\n  " + String.join("\n  ", bad));
    }

    @Test
    void compiledPublicSignaturesNameNoTempoGeometry() throws Exception {
        Rule rule = rule();
        List<String> units = compiledUnits();
        assertTrue(units.size() > 100, () -> "the class scan found only " + units);
        List<String> bad = new ArrayList<>();
        for (String unit : units) {
            collect(Class.forName(unit, false, getClass().getClassLoader()), rule, bad);
        }
        assertTrue(bad.isEmpty(),
            () -> "public Java signatures name a Tempo geometry type:\n  " + String.join("\n  ", bad));
    }

    /**
     * every top-level class the library ships under com.tempo outside com.tempo.internal,
     * read from the classes directory or jar that holds {@link Composer}.
     */
    private static List<String> compiledUnits() throws IOException, URISyntaxException {
        Path location = Path.of(Composer.class.getProtectionDomain().getCodeSource()
            .getLocation().toURI());
        List<String> entries = new ArrayList<>();
        if (Files.isDirectory(location)) {
            try (Stream<Path> files = Files.walk(location)) {
                files.filter(Files::isRegularFile)
                    .map(f -> location.relativize(f).toString().replace('\\', '/'))
                    .forEach(entries::add);
            }
        } else {
            try (JarFile jar = new JarFile(location.toFile())) {
                jar.stream().map(JarEntry::getName).forEach(entries::add);
            }
        }
        TreeSet<String> units = new TreeSet<>();
        for (String entry : entries) {
            if (entry.startsWith("com/tempo/") && !entry.startsWith("com/tempo/internal/")
                    && entry.endsWith(".class") && !entry.contains("$")) {
                units.add(entry.substring(0, entry.length() - ".class".length()).replace('/', '.'));
            }
        }
        return List.copyOf(units);
    }

    private static void collect(Class<?> type, Rule rule, List<String> bad) {
        if (!Modifier.isPublic(type.getModifiers())) {
            return;
        }
        List<String> signatures = new ArrayList<>();
        signatures.add(type.getName());
        if (type.getGenericSuperclass() != null) {
            signatures.add(type.getName() + " extends " + type.getGenericSuperclass().getTypeName());
        }
        for (var iface : type.getGenericInterfaces()) {
            signatures.add(type.getName() + " implements " + iface.getTypeName());
        }
        for (Method m : type.getDeclaredMethods()) {
            if (Modifier.isPublic(m.getModifiers()) && !m.isSynthetic()) {
                signatures.add(m.toGenericString());
            }
        }
        for (Constructor<?> c : type.getDeclaredConstructors()) {
            if (Modifier.isPublic(c.getModifiers())) {
                signatures.add(c.toGenericString());
            }
        }
        for (Field f : type.getDeclaredFields()) {
            if (Modifier.isPublic(f.getModifiers())) {
                signatures.add(f.toGenericString());
            }
        }
        if (type.isRecord()) {
            for (RecordComponent rc : type.getRecordComponents()) {
                signatures.add(type.getName() + " component " + rc.getGenericType().getTypeName());
            }
        }
        for (String signature : signatures) {
            if (rule.violates(signature)) {
                bad.add(signature);
            }
        }
        for (Class<?> nested : type.getDeclaredClasses()) {
            collect(nested, rule, bad);
        }
    }
}
