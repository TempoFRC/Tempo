import { describe, expect, it } from "vitest";
import { buildSensorLookup, sensorCodeIdentifiers, sensorCodeNameIssue, sensorCondition, sensorWithCodeName } from "./sensorLookup";

const lookup = buildSensorLookup([
  { id: "full", label: "Hopper full", codeRefs: { java: "hopperFull()", python: "hopper_full", cpp: "hopperFull" } },
  { id: "beam", label: "", codeRefs: { java: "beam", python: "", cpp: "robot.beam" } },
  { id: "full", label: "Duplicate", codeRefs: { java: "other", python: "other", cpp: "other" } },
]);

describe("sensor lookup", () => {
  it("keeps the first sensor for an id and its code name per language", () => {
    expect([...lookup.keys()]).toEqual(["full", "beam"]);
    expect(lookup.get("full")).toEqual({ id: "full", label: "Hopper full", codeRefs: { java: "hopperFull()", python: "hopper_full", cpp: "hopperFull" } });
  });

  it("finds a sensor by its code name in one language", () => {
    expect(sensorWithCodeName(lookup, "hopperFull()", "java")?.id).toBe("full");
    expect(sensorWithCodeName(lookup, "hopperFull", "java")).toBeUndefined();
    expect(sensorWithCodeName(lookup, "hopperFull", "cpp")?.id).toBe("full");
    expect(sensorWithCodeName(lookup, "", "python")).toBeUndefined();
  });

  it("passes a Java sensor method through a lambda and every other code name as it is", () => {
    expect(sensorCondition("hopperFull()", "java")).toBe("() -> hopperFull()");
    expect(sensorCondition("atSpeed", "java")).toBe("atSpeed");
    expect(sensorCondition("hopper_full", "python")).toBe("hopper_full");
    expect(sensorCondition("hopperFull", "cpp")).toBe("hopperFull");
  });

  it("names what stops a sensor from being written in a language", () => {
    const full = lookup.get("full")!, beam = lookup.get("beam")!;
    expect(sensorCodeNameIssue(full, "java")).toBeNull();
    expect(sensorCodeNameIssue(beam, "python")).toBe("The sensor beam has no Python code name. Set it in Sensors to export Python code.");
    expect(sensorCodeNameIssue(beam, "cpp")).toMatch(/^The sensor beam has a C\+\+ code name that isn't usable\. Use only letters/);
  });

  it("reserves every identifier a path's sensors write, across languages", () => {
    expect(sensorCodeIdentifiers(lookup, ["full", "missing", ""])).toEqual(["hopperFull", "hopper_full", "hopperFull"]);
  });
});
