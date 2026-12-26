import { expect, it } from "vitest";
import { gradleRioPin } from "./gradleRio";

it.each([
  'id "org.wpilib.GradleRIO" version "2027.1-1.0"',
  'id("org.wpilib.GradleRIO") version "2027.1-1.0"',
  'id("org.wpilib.GradleRIO") version("2027.1-1.0")',
  'id("org.wpilib.GradleRIO").version("2027.1-1.0")',
  "id('org.wpilib.GradleRIO')\n  .version /* pin */ ( '2027.1-1.0' )",
  'id("org.wpilib.GradleRIO").version("2027.1-1.0").apply(false)',
])("reads a literal Groovy or Kotlin plugin request: %s", (line) => {
  expect(gradleRioPin(`plugins { ${line} }`)).toEqual({ gradleRio: "2027.1-1.0" });
});

it.each([
  'id "org.wpilib.GradleRIO" version wpilibVersion',
  'id("org.wpilib.GradleRIO") version(wpilibVersion)',
  'id("org.wpilib.GradleRIO").version(providers.gradleProperty("wpilib").get())',
  'id("org.wpilib.GradleRIO").version("${wpilibVersion}")',
  'id("org.wpilib.GradleRIO").version("2027.0.0-alpha-8" + suffix)',
  'id("org.wpilib.GradleRIO") version "2027.0.0-alpha-8" + suffix',
  'id("org.wpilib.GradleRIO") version("2027.0.0-alpha-8"',
  'id("org.wpilib.GradleRIO").version()',
  'id("org.wpilib.GradleRIO").version("2026.2.+")',
  'id("org.wpilib.GradleRIO" version "2027.0.0-alpha-8"',
  'id("org.wpilib.GradleRIO") version ""',
  'id("org.wpilib.GradleRIO").version("2026.2.1").apply()',
  String.raw`id("org.wpilib.\u0047radleRIO").version("2027.1-1.0")`,
  'id("org.wpilib.GradleRIO") version "2027.0.0-alpha-7"; id("org.wpilib.GradleRIO") version "2027.0.0-alpha-8"',
  'alias(libs.plugins.wpilib)',
  'alias(company.plugins.robot)',
])("marks an unresolved request without guessing a version: %s", (line) => {
  expect(gradleRioPin(`plugins { ${line} }`)).toEqual({ gradleRio: null, gradleRioUnresolved: true });
});

it("ignores comments, script strings, nested calls and plugins with similar IDs", () => {
  const build = `
    // plugins { id("org.wpilib.GradleRIO") version "2026.2.1" }
    /* plugins { id("org.wpilib.GradleRIO") version "2026.2.1" } */
    def example = """
      plugins { id("org.wpilib.GradleRIO") version "2026.2.1" }
    """
    plugins { id "org.wpilib.GradleRIO.extra" version "1.0.0" }
    tasks { plugins { id "org.wpilib.GradleRIO" version "2026.2.1" } }
  `;
  expect(gradleRioPin(build)).toEqual({ gradleRio: null });
});

it("uses a literal settings default only for a versionless GradleRIO request", () => {
  const build = 'plugins { id("org.wpilib.GradleRIO") }';
  const settings = 'pluginManagement { plugins { id("org.wpilib.GradleRIO").version("2027.0.0-alpha-8") } }';
  expect(gradleRioPin(build)).toEqual({ gradleRio: null });
  expect(gradleRioPin(build, settings)).toEqual({ gradleRio: "2027.0.0-alpha-8" });
  expect(gradleRioPin("plugins { java }", settings)).toEqual({ gradleRio: null, gradleRioUnresolved: true });
  expect(gradleRioPin(build.replace(")", ') version "2027.0.0-alpha-7"'), settings)).toEqual({ gradleRio: "2027.0.0-alpha-7" });
});

it.each([
  'pluginManagement { plugins { id "org.wpilib.GradleRIO" version wpilibVersion } }',
  'pluginManagement { resolutionStrategy { eachPlugin { useVersion(wpilibVersion) } } }',
  'pluginManagement { includeBuild("build-logic") }',
])("refuses an ambiguous pluginManagement declaration: %s", (settings) => {
  expect(gradleRioPin('plugins { id("org.wpilib.GradleRIO") }', settings)).toEqual({ gradleRio: null, gradleRioUnresolved: true });
});

it("doesn't treat an indirect GradleRIO application as a missing pin", () => {
  const build = 'buildscript { dependencies { classpath "edu.wpi.first:GradleRIO:2027.1-1.0" } }\napply plugin: "org.wpilib.GradleRIO"';
  expect(gradleRioPin(build)).toEqual({ gradleRio: null, gradleRioUnresolved: true });
});

it("checks every top-level plugins block in a Gradle build", () => {
  const build = 'plugins { id "java" }\nplugins { id("org.wpilib.GradleRIO").version("2027.1-1.0") }';
  expect(gradleRioPin(build)).toEqual({ gradleRio: "2027.1-1.0" });
  expect(gradleRioPin(build + '\nplugins { id "org.wpilib.GradleRIO" version "2026.2.1" }'))
    .toEqual({ gradleRio: null, gradleRioUnresolved: true });
});

it("ignores plugin declarations in Groovy slashy strings", () => {
  const fake = 'plugins { id("org.wpilib.GradleRIO") version "2026.2.1" }';
  expect(gradleRioPin(`def example = /\n${fake}\n/\ndef other = $/\n${fake}\n/$`)).toEqual({ gradleRio: null });
});

it("doesn't assume a year when an applied script may supply the plugin", () => {
  expect(gradleRioPin('apply from: "versions.gradle"')).toEqual({ gradleRio: null, gradleRioUnresolved: true });
  expect(gradleRioPin('apply(from = "versions.gradle.kts")')).toEqual({ gradleRio: null, gradleRioUnresolved: true });
  expect(gradleRioPin('apply plugin: "java"')).toEqual({ gradleRio: null });
});

it("ignores nested Kotlin block comments without hiding the next real request", () => {
  const build = `/* example /* note */
    plugins { id("org.wpilib.GradleRIO") version "2026.2.1" }
  */
  plugins { id("org.wpilib.GradleRIO").version("2027.1-1.0") }`;
  expect(gradleRioPin(build, "", { build: true })).toEqual({ gradleRio: "2027.1-1.0" });
});

it.each([
  'apply from: "configure-plugins.gradle"',
  'apply(from = "configure-plugins.gradle.kts")',
])("refuses a literal pin when settings applies another script: %s", (settings) => {
  const build = 'plugins { id("org.wpilib.GradleRIO").version("2027.0.0-alpha-8") }';
  expect(gradleRioPin(build, settings)).toEqual({ gradleRio: null, gradleRioUnresolved: true });
  expect(gradleRioPin(build, "// " + settings)).toEqual({ gradleRio: "2027.0.0-alpha-8" });
});
