// google-java-format 1.15.0, the formatter Spotless 6.12.0 runs in the
// AdvantageKit template's build (googleJavaFormat() with removeUnusedImports()),
// run on the machine's java from the jars a Gradle build fetched into the
// Gradle cache. Null when the jars or a java are missing.
import { execFileSync } from "node:child_process";
import { existsSync, readdirSync } from "node:fs";
import { homedir } from "node:os";
import { join } from "node:path";

const CACHE = join(process.env.GRADLE_USER_HOME ?? join(homedir(), ".gradle"), "caches/modules-2/files-2.1");

/** the cached jar of `group:artifact`, at `version` or else the newest one cached. */
function cachedJar(group: string, artifact: string, version?: string): string | null {
  const folder = join(CACHE, group, artifact);
  if (!existsSync(folder)) return null;
  const versions = readdirSync(folder).filter((entry) => !version || entry === version).sort().reverse();
  for (const entry of versions) {
    for (const hash of readdirSync(join(folder, entry))) {
      const jar = join(folder, entry, hash, `${artifact}-${entry}.jar`);
      if (existsSync(jar)) return jar;
    }
  }
  return null;
}

/** javac's packages google-java-format reads, which Java 16 and later keep closed unless exported. */
const EXPORTS = ["api", "code", "file", "parser", "tree", "util"].map((name) => `--add-exports=jdk.compiler/com.sun.tools.javac.${name}=ALL-UNNAMED`);

function formatter(): ((source: string) => string) | null {
  const jars = [cachedJar("com.google.googlejavaformat", "google-java-format", "1.15.0"),
    cachedJar("com.google.guava", "guava", "31.0.1-jre") ?? cachedJar("com.google.guava", "guava"), cachedJar("com.google.guava", "failureaccess")];
  if (jars.some((jar) => jar === null)) return null;
  try { execFileSync("java", ["-version"], { stdio: "ignore" }); } catch { return null; }
  const classpath = jars.join(process.platform === "win32" ? ";" : ":");
  return (source) => execFileSync("java", [...EXPORTS, "-cp", classpath, "com.google.googlejavaformat.java.Main", "-"],
    { input: source, encoding: "utf8", timeout: 60_000 });
}

/** the Java source as the AdvantageKit template's Spotless step leaves it; null without the formatter. */
export const GOOGLE_JAVA_FORMAT = formatter();
