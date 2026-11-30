package com.tempo;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;

/** Startup pack discovery shared by robot and simulation configuration. */
final class PackSelection {
    private PackSelection() {}

    static Path deployDirectory() {
        try {
            return edu.wpi.first.wpilibj.Filesystem.getDeployDirectory().toPath();
        } catch (LinkageError unavailable) {
            // Headless wrapper tests may have WPILib classes without its runtime libraries.
            return Path.of(System.getProperty("user.dir"), "src/main/deploy");
        }
    }

    // each warning prints once per process, however often the config is applied
    private static final java.util.Set<String> SAID = java.util.concurrent.ConcurrentHashMap.newKeySet();

    /**
     * file names in the order of their UTF-8 bytes, the order Python and C++ list them in. A
     * {@code String} compares by UTF-16 unit, which puts a character outside the basic plane
     * before U+E000 to U+FFFF.
     */
    static final java.util.Comparator<String> BY_UTF8 = (a, b) -> java.util.Arrays.compareUnsigned(
        a.getBytes(java.nio.charset.StandardCharsets.UTF_8),
        b.getBytes(java.nio.charset.StandardCharsets.UTF_8));

    static GamePack load(Path deploy) {
        return load(deploy, PackSelection::say);
    }

    private static void say(String warning) {
        if (SAID.add(warning) && !com.tempo.internal.TempoConsole.quiet()) {
            System.err.println(warning);
        }
    }

    /**
     * the pack in {@code deploy/tempo}, else the bundled default. {@code game.toml} is the pack
     * whenever it is there: a deploy that does not delete old files leaves earlier packs on the
     * robot beside it, so the others are named to {@code warn} and ignored. A lone pack under
     * another name loads with a warning. Several packs with no {@code game.toml} among them give
     * no way to choose and are refused.
     */
    static GamePack load(Path deploy, java.util.function.Consumer<String> warn) {
        Path directory = deploy.resolve("tempo");
        try {
            if (Files.notExists(directory)) return BundledPackLoader.defaultPack();
            if (!Files.isDirectory(directory)) {
                throw new TempoException("[Tempo] deploy/tempo must be a directory");
            }
            java.util.List<String> names;
            try (var files = Files.list(directory)) {
                names = files.map(path -> path.getFileName().toString())
                    .filter(name -> name.toLowerCase(Locale.ROOT).endsWith(".toml"))
                    .sorted(BY_UTF8).toList();
            }
            if (names.isEmpty()) return BundledPackLoader.defaultPack();
            String name;
            if (names.contains("game.toml")) {
                name = "game.toml";
                if (!Files.isRegularFile(directory.resolve(name))) {
                    throw new TempoException("[Tempo] deploy/tempo/game.toml must be a regular file");
                }
                if (names.size() > 1) {
                    warn.accept("[Tempo] ignoring extra game packs in deploy/tempo: "
                        + String.join(", ", names.stream().filter(other -> !other.equals("game.toml")).toList())
                        + ". Only game.toml is loaded. Delete them from the project; if they are only on"
                        + " the robot, set deleteOldFiles = true in build.gradle and deploy again.");
                }
            } else if (names.size() > 1) {
                throw new TempoException("[Tempo] deploy/tempo holds several game packs and none is named"
                    + " game.toml (" + String.join(", ", names) + "); name the one to load game.toml and"
                    + " delete the others. If they are only on the robot, set deleteOldFiles = true in"
                    + " build.gradle and deploy again.");
            } else {
                name = names.get(0);
                if (!Files.isRegularFile(directory.resolve(name))) {
                    throw new TempoException("[Tempo] deploy/tempo/" + name + " must be a regular file");
                }
                warn.accept("[Tempo] loaded the game pack deploy/tempo/" + name + "; name it game.toml."
                    + " If the project has no such file, it is an old one left on the robot: set"
                    + " deleteOldFiles = true in build.gradle and deploy again.");
            }
            return GamePack.load(directory.resolve(name));
        } catch (IOException error) {
            throw new TempoException("[Tempo] cannot read deploy game pack: " + directory, error);
        }
    }
}
