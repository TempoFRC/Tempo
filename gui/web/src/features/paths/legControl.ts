import type { Option } from "../../components/form/SegmentedControl";
import type { NameKey } from "../../vocabulary/names";

/** a waypoint's arrival choices, named through `name`, the editor's names: Keep moving or
 *  Through, Stop, Stop and wait or Pause; the last waypoint's moving finish reads Finish
 *  moving or End velocity. */
export function junctions(name: (key: NameKey) => string, last = false): readonly Option[] {
  return [
    { value: "smooth", label: name(last ? "arrival.finish" : "arrival.through") },
    { value: "stop", label: "Stop" },
    { value: "wait", label: name("arrival.pause") },
  ];
}
