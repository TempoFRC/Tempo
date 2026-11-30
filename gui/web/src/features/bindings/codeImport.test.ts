import { describe, expect, it } from "vitest";
import { discoverFromCode, MissingAnnotationList, robotProjectRoot, type CodeReader } from "./codeImport";

function reader(files: Record<string, string>): CodeReader & { listed: string[][] } {
  const listed: string[][] = [];
  return {
    listed,
    list: async (root, extensions) => {
      listed.push(extensions);
      return Object.keys(files)
        .filter((path) => path.startsWith(`${root}/`) && extensions.some((ext) => path.endsWith(`.${ext}`)))
        .map((path) => path.slice(root.length + 1)).sort();
    },
    read: async (root, path) => {
      const text = files[`${root}/${path}`];
      if (text === undefined) throw new Error(`Cannot open source file ${path}: No such file or directory (os error 2)`);
      return text;
    },
  };
}

describe("robotProjectRoot", () => {
  it("steps out of a Gradle source root and keeps any other folder", () => {
    expect(robotProjectRoot("/home/team/robot/src/main/java")).toBe("/home/team/robot");
    expect(robotProjectRoot("C:\\team\\robot\\src\\main\\java\\")).toBe("C:\\team\\robot");
    expect(robotProjectRoot("/home/team/robot")).toBe("/home/team/robot");
    expect(robotProjectRoot("/home/team/robot/src/main/cpp")).toBe("/home/team/robot");
    expect(robotProjectRoot("/home/team/robot/src/main/java/frc/robot")).toBe("/home/team/robot");
    expect(robotProjectRoot("C:\\team\\robot\\src\\main\\cpp\\subsystems")).toBe("C:\\team\\robot");
    expect(robotProjectRoot("/home/team/src/main/java-old")).toBe("/home/team/src/main/java-old");
  });
});

describe("discoverFromCode", () => {
  it("reads Java from the processor's list in the build output", async () => {
    const { found } = await discoverFromCode({ codebaseDir: "/r/src/main/java", codebaseFile: "frc/robot/Autos.java", lang: "java" }, reader({
      "/r/build/classes/java/main/META-INF/tempo/bindings.json": JSON.stringify({
        schema: "tempo.bindings/v1", language: "java",
        commands: [{ name: "intake", owner: "frc.robot.Autos" }], sensors: [{ name: "ready", owner: "frc.robot.Other" }],
      }),
    }));
    expect(found.map((entry) => [entry.name, !!entry.unusable])).toEqual([["intake", false], ["ready", true]]);
  });

  it("names the missing annotation processor in plain words when there is no Java list", async () => {
    const read = discoverFromCode({ codebaseDir: "/r/src/main/java", codebaseFile: "", lang: "java" }, reader({}));
    await expect(read).rejects.toBeInstanceOf(MissingAnnotationList);
    await expect(read).rejects.toThrow(/^Tempo's annotation processor isn't set up in this project/);
    await expect(read).rejects.not.toThrow(/annotationProcessor|build\.gradle|com\.tempo/);
  });

  it("reports an unreadable robot folder as itself, not as a missing annotation processor", async () => {
    const broken: CodeReader = {
      list: async () => [],
      read: async () => { throw new Error("Cannot open codebase directory: Permission denied (os error 13)"); },
    };
    const read = discoverFromCode({ codebaseDir: "/r/src/main/java", codebaseFile: "", lang: "java" }, broken);
    await expect(read).rejects.not.toBeInstanceOf(MissingAnnotationList);
    await expect(read).rejects.toThrow(/Permission denied/);
  });

  it("scans Python sources and holds names outside the autos module back", async () => {
    const { found } = await discoverFromCode({ codebaseDir: "/r", codebaseFile: "autos.py", lang: "python" }, reader({
      "/r/autos.py": "intake = tempo_command(superstructure.intake())\n",
      "/r/subsystems/shooter.py": "at_speed = tempo_sensor(lambda: True)\n",
      "/r/README.md": "intake = tempo_command(x)\n",
    }));
    expect(found).toEqual([
      { kind: "command", name: "intake", where: "autos.py", line: 1 },
      { kind: "sensor", name: "at_speed", where: "subsystems/shooter.py", line: 1,
        unusable: "it is declared in subsystems/shooter.py, not in the autos file autos.py" },
    ]);
  });

  it("scans every C++ header and source", async () => {
    const files = reader({
      "/r/include/Autos.h": "TEMPO_COMMAND Intake();\n",
      "/r/cpp/Autos.cpp": "TEMPO_COMMAND Autos::Intake() { return frc2::cmd::None(); }\n",
    });
    const { found } = await discoverFromCode({ codebaseDir: "/r", codebaseFile: "cpp/Autos.cpp", lang: "cpp" }, files);
    expect(files.listed).toEqual([["h", "hh", "hpp", "cc", "cpp", "cxx"]]);
    expect(found.map((entry) => [entry.name, entry.where])).toEqual([["Intake", "cpp/Autos.cpp"], ["Intake", "include/Autos.h"]]);
  });

  it("reports a source it cannot read and keeps scanning the rest", async () => {
    const files = reader({ "/r/autos.py": "intake = tempo_command(x)\n", "/r/huge.py": "" });
    const read = files.read;
    files.read = async (root, path) => {
      if (path === "huge.py") throw new Error("Source files must be no larger than 4 MiB.");
      return read(root, path);
    };
    const { found, unreadable } = await discoverFromCode({ codebaseDir: "/r", codebaseFile: "", lang: "python" }, files);
    expect(found.map((entry) => entry.name)).toEqual(["intake"]);
    expect(unreadable).toEqual([{ file: "huge.py", reason: "Source files must be no larger than 4 MiB." }]);
  });

  it("asks for the code folder before looking", async () => {
    await expect(discoverFromCode({ codebaseDir: " ", codebaseFile: "", lang: "python" }, reader({}))).rejects.toThrow(/robot project/);
    await expect(discoverFromCode({ codebaseDir: "~/FRC/RobotCode-2026/src/main/java", codebaseFile: "", lang: "java" }, reader({})))
      .rejects.toThrow(/is not a full path/);
  });

  it("keeps the reader's reason when the Java list cannot be read", async () => {
    await expect(discoverFromCode({ codebaseDir: "/r/src/main/java", codebaseFile: "", lang: "java" }, reader({})))
      .rejects.toThrow(/\(Cannot open source file build\/classes/);
  });

  it("scans a GradleRIO C++ project's headers beside its sources", async () => {
    const files = reader({
      "/r/src/main/include/Autos.h": "TEMPO_SENSOR ready = [] { return true; };\n",
      "/r/src/main/cpp/Autos.cpp": "TEMPO_COMMAND Intake();\n",
    });
    const { found } = await discoverFromCode({ codebaseDir: "/r/src/main/cpp", codebaseFile: "Autos.cpp", lang: "cpp" }, files);
    expect(found.map((entry) => [entry.name, entry.where])).toEqual([["Intake", "cpp/Autos.cpp"], ["ready", "include/Autos.h"]]);
  });
});

it("locates Java annotations in any owning file without reading commented or quoted annotations", async () => {
  for (const ending of ["\n", "\r\n", "\r"]) {
    const { found } = await discoverFromCode({ codebaseDir: "/r/src/main/java", codebaseFile: "frc/robot/Autos.java", lang: "java" }, reader({
      "/r/build/classes/java/main/META-INF/tempo/bindings.json": JSON.stringify({ schema: "tempo.bindings/v1", language: "java",
        commands: [{ name: "intake", owner: "frc.robot.subsystems.Intake" }], sensors: [{ name: "ready", owner: "frc.robot.controls.Shooter" }] }),
      "/r/src/main/java/frc/robot/subsystems/Intake.java": ["class Intake {", "// @TempoCommand Command intake;", "@TempoCommand Command intake;", "}"].join(ending),
      "/r/src/main/java/frc/robot/controls/Shooter.java": ["class Shooter {", 'String ignored = "@TempoSensor BooleanSupplier ready;";', "@TempoSensor BooleanSupplier ready;", "}"].join(ending),
    }));
    expect(found.map(({ name, file, line }) => ({ name, file, line }))).toEqual([
      { name: "intake", file: "src/main/java/frc/robot/subsystems/Intake.java", line: 3 },
      { name: "ready", file: "src/main/java/frc/robot/controls/Shooter.java", line: 3 },
    ]);
  }
});
