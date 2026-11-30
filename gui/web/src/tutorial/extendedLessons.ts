import { formatMeasurementValue, SI_UNITS, measurement, quantityText, type QuantityText } from "../units/measurements";
import { escapeRegExp } from "../code/codeSyntax";
import { ALLIANCE_OPTIONS } from "../features/autos/labels";
import type { LessonStep } from "./lessons";
import { authoring, card, choose, chooseLengthUnit, click, field, home, itemAccess, label, lesson, mode, nav, openPath, openSection, pathAccess, pathContext, play, positionContext, section, select, selected, toNav, type, typeQuantity, type StepContext } from "./stepModel";
import { practiceFile, ROBOT_PROJECT_LESSON } from "./practiceProject";
import type { Piece } from "../features/robotCode/destinations";
import { NESTED_AUTO_NAME, PRACTICE_AUTO_NAME, RETURN_PATH_NAME } from "./practiceWorkspace";

export type ExtendedCheck = "review" | "java-edit" | "repair-code" | "python-edit" | "cpp-edit" | "rotation-edit" | "code-played"
  | "auto-path" | "auto-wait" | "auto-command" | "auto-played" | "robot-frame" | "robot-bumper" | "robot-limits" | "robot-played"
  | "avoid-zone" | "crossing-played" | "pack-edit" | "backdrop" | "red-origin" | "mirror-played" | "neutral-origin" | "reset-off"
  | "save-pose" | "link-pose" | "move-pose" | "unlink-pose" | "pose-played" | "parallel-group" | "race-group" | "deadline-group"
  | "sensor-check" | "nested-auto" | "hook-played" | "command-link" | "sensor-link" | "extension-effect" | "drive-until" | "drive-limit" | "failure-policy" | "finish-moving" | "actions-played"
  | "home-folder" | "workspace-roundtrip" | "code-name" | "numeric-expression" | "keyboard-edit" | "timeline-inspect" | "color-theme" | "keybind"
  | "folder-chosen" | "setup-file" | "autos-file" | "poses-file" | "files-written" | "drive-connected" | "file-changed" | "already-in" | "write-from-code"
  | "robot-mass" | "mass-in-code" | "pack-copied" | "read-back" | "sync-connected" | "live-written";

/** the path's own panel, with nothing selected. */
const outline: StepContext = { ...pathContext, access: pathAccess("path", "Path") };
const position = positionContext();
const code: StepContext = { ...pathContext, access: [authoring("code")] };
const auto: StepContext = { screen: "auto", document: "tutorial-auto" };
const robot: StepContext = { screen: "robot", unitsScope: "robot" };
const codeHome: StepContext = { screen: "code" };
const codeSection = (id: string) => `[data-code-section="${id}"]`;
/** the Code screen's panel tab that lists the generated code, labelled Code. */
const filesTab = '[role="tab"][data-value="files"]';
/** the Code screen's Code tab, where each row and its settings are. */
const codeFiles: StepContext = access(codeHome, filesTab, "Click the Code tab.", `${filesTab}[aria-selected="true"]`);
const codeSectionContext = (id: string, name: string): StepContext => access(codeFiles, codeSection(id), `Click ${name}.`, `${codeSection(id)}[aria-selected="true"]`);
/** the selected row's Copy, in the bar over its code. */
const copyFile = '.rcode-file__bar [data-tutorial="code-file-copy"]';
/** a piece's row in the Code screen's list; the waypoints' row is named for its route. */
const pieceRow = (piece: Piece) => piece === "poses" ? "waypoints" : piece;
/** a piece's row selected, named by its file once it has one. */
const pieceContext = (piece: Piece) => codeSectionContext(pieceRow(piece), `{file:${piece}}`);
/** Create a file on the card of a piece that has no file; the practice project names the file itself. */
const createFile = (piece: Piece, check: LessonStep["check"], why = "") =>
  click(`create-${piece}`, "Click Create a file.", `[data-tutorial="code-create-${piece}"]`, pieceContext(piece), why, check);
/** a document's row or card in the header's quick switch. */
const switchItem = (id: string) => `[data-switch-item="${id}"]`;
const pack: StepContext = { screen: "packs", document: "practice-rebuilt-2026" };
const settings: StepContext = { screen: "settings" };
const poses: StepContext = { screen: "poses" };
const commands: StepContext = { screen: "commands" };
const sensors: StepContext = { screen: "sensors" };
const returnPosition = positionContext(1, "tutorial-return");
function access(context: StepContext, target: string, goal: string, ready: string): StepContext {
  return { ...context, access: [...context.access ?? [], { target, goal, ready }] };
}
const tab = (context: StepContext, value: string, name: string): StepContext => access(context,
  `[role="tab"][data-value="${value}"]`, `Click ${name}.`, `[role="tab"][data-value="${value}"][aria-selected="true"]`);
const rotations: StepContext = { ...pathContext, access: itemAccess("", "the rotation target", '[data-item-panel^="rot:"]', '[data-item-key^="rot:"]') };
/** Waypoint 1 with one of its sections open. */
const waypointSection = (id: string, name: string): StepContext => ({ ...pathContext, access: [authoring(), selected(1), section(id, name)] });
const avoidZone: StepContext = { ...pathContext, access: itemAccess("avoid:0", "the avoid zone") };
const packToml = tab(pack, "toml", "TOML"), reference = tab(pack, "reference", "Reference");
const browseReference = access(reference, ".pack-reference__browse", "Click Browse topics.", label("Search reference"));
const backdrop = access(pack, '[aria-controls="pack-backdrop-settings"]', "Open Image & calibration.",
  '[aria-controls="pack-backdrop-settings"][aria-expanded="true"]');
const commandRow = '[role="listbox"][aria-label="Commands"] [role="option"][data-entry-id="practice-collect"]';
const sensorRow = '[role="listbox"][aria-label="Sensors"] [role="option"][data-entry-id="practice-piece"]';
/** a tab of the Library screen: "commands" or "sensors". */
const libraryTab = (view: string) => `[aria-label="Library"] [role="tab"][data-value="${view}"]`;
/** the details panel's code name in the robot project's language. */
const projectCodeName = "[data-project-language] input";
const collect = access(commands, commandRow, "Click Collect in Commands.", `${commandRow}[aria-selected="true"]`);
const piece = access(sensors, sensorRow, "Click Has piece.", `${sensorRow}[aria-selected="true"]`);
const pickup = access(poses, '[role="option"][aria-label="Waypoint Pickup"]', "Click Pickup.", '[role="option"][aria-label="Waypoint Pickup"][aria-selected="true"]');
// Use data-row hooks for controls whose labels depend on Simple names.
const toleranceCustom = '[data-row="arrival-tolerance"] [data-value="custom"]';
const tolerance = access(position, toleranceCustom, "Click Custom in {arrival.tolerance}.", `${toleranceCustom}[aria-checked="true"]`);
const colors = tab(settings, "appearance", "Appearance"), keybinds = tab(settings, "shortcuts", "Shortcuts");
/** Settings > Robot code, where the robot project's folder and language are. */
const codeSettings = tab(settings, "robot-code", "Robot code");
/** the autos file's Live update switch, in its settings on the Code screen. */
const liveUpdate = pieceContext("autos");
// Code is a tab of the panel, so these steps need only the path.
const codeFrom = (document = "tutorial-route"): StepContext => ({ ...pathContext, document });

/** a step selected in the step graph, or a group's box there. */
const autoNode = (node: string): StepContext => ({ ...auto, node, access: [
  { target: `[data-testid="step-${node}"]`, goal: "Click the step in Steps.", ready: `[data-testid="step-${node}"][aria-pressed="true"]` }] });
const endingTrigger = '[data-section="auto.ending"] > button';
const ending = access(autoNode("practice-drive"), endingTrigger, "Open Ending early.", `${endingTrigger}[aria-expanded="true"]`);
/** the drive's Waypoint commands, a section that starts closed. */
const driveCommands = access(autoNode("practice-drive"), '[data-section="auto.commands"] > button', "Open Waypoint commands.",
  '[data-section="auto.commands"] > button[aria-expanded="true"]');
const driveHook = access(driveCommands, '[data-testid="step-run-commands"] [data-run-entry]',
  "Click the waypoint command.", '[data-testid="step-run-commands"] [data-run-entry][aria-expanded="true"]');
const nodeClick = (node: string, name: string) => click(`select-${node}`, `Click ${name} in Steps.`, `[data-testid="step-${node}"]`, auto);
/** a group's type, a segmented control in the group's panel. */
const groupType = (id: string, name: string, why = "", check: LessonStep["check"] = "action") =>
  click(id, `Click ${name} in Type.`, `[aria-label="Type"] [data-value="${id}"]`, autoNode("practice-group"), why, check);
const openAuto = () => click("open-auto", `Open ${PRACTICE_AUTO_NAME}.`, card("tutorial-auto"), { screen: "home" });
const codeTab = (id: string, context: StepContext = pathContext) => click(id, "Click Code.", mode("code"), context);
const closeDialog = (id: string) => click(id, "Close Settings.", label("Close"), settings);
/** the generated code's language, chosen in Settings > Robot code, then back to the path's Code tab. */
const language = (id: string, value: "python" | "cpp", name: string) => [
  click(`${id}-settings`, "Click Settings.", nav("settings"), code),
  click(`${id}-robot-code`, "Click Robot code.", '[role="tab"][data-value="robot-code"]', settings),
  click(`${id}-language`, `Click ${name} in Language.`, `[aria-label="Robot code language"] [data-value="${value}"]`, codeSettings,
    `Paths write their code in the robot project's language.`),
  closeDialog(`${id}-close`),
];
function replace(id: string, goal: string, target: string, find: string, value: string, result: string, context: StepContext, check: LessonStep["check"], why: QuantityText = ""): LessonStep {
  return { ...click(id, goal, target, context, why, check), action: { kind: "replace", find, value, result } };
}
const destinationResult = (x: string) => `\\.to\\(\\s*${escapeRegExp(x)}\\s*,\\s*4(?:\\.0+)?\\s*\\)`;
const sourceLiteral = (value: string) => Number.isFinite(Number(value)) ? formatMeasurementValue(Number(value), "m", SI_UNITS) : value;
const destination = (id: string, from: string, to: string, check: LessonStep["check"]) => replace(id,
  `In .to(${sourceLiteral(from)}, 4), change ${sourceLiteral(from)} to ${sourceLiteral(to)}.`, label("path code"), `\\.to\\(\\s*${from.replace(".", "\\.")}(?:\\.0+)?\\s*,`, `.to(${to},`, destinationResult(to), { ...code, language: check === "python-edit" ? "python" : check === "cpp-edit" ? "cpp" : "java" }, check, to === "?" ? "" : quantityText`X is ${measurement(Number(to), "m")} on the field.`);

export const EXTENDED_LESSONS = [
  lesson("code-round-trip", "Code and canvas", "Edit and repair a path in three languages.", [
    openPath(), codeTab("code"),
    destination("java", "8", "8.5", "java-edit"),
    destination("invalid", "8.5", "?", "invalid-code"),
    replace("repair", "In .to(?, 4), replace ? with 8.5.", label("path code"), "\\?", "8.5", destinationResult("8.5"), code, "repair-code", "The route stays put until this error is fixed."),
    ...language("python", "python", "Python"),
    destination("python", "8.5", "9", "python-edit"),
    ...language("cpp", "cpp", "C++"),
    destination("cpp", "9", "9.5", "cpp-edit"),
    click("list", "Click Properties.", mode("list"), code),
    select(1), openSection("rotation", "Rotation", { ...pathContext, access: [authoring(), selected(1)] }),
    click("rotation", "Click Rotation in the Rotation section.", label("Add rotation target"), waypointSection("rotation", "Rotation"), "A rotation target turns the robot part of the way to a waypoint."),
    typeQuantity("deg", "rotation-angle", "Enter {value} in Rotation.", '[data-testid^="rot-row-"] input[aria-label="rotation angle"]', 45, rotations, "", "rotation-edit"),
    click("close-rotation", "Click Deselect.", '[aria-label="Selection"] [aria-label="Deselect"]', rotations),
    play("replay-code", "code-played"),
  ]),
  lesson("autos", "Build an auto", "Put drives and commands in order.", [
    { ...openAuto(), why: "An auto runs drives and commands in order." }, nodeClick("practice-return", "Drive"),
    ...choose("drive", "Path", "tutorial-return", `Path|${RETURN_PATH_NAME}`, autoNode("practice-return"), "", "auto-path"),
    nodeClick("practice-wait", "Wait"),
    type("wait", "Enter 1.5 in Wait for.", label("wait seconds"), "1.5", autoNode("practice-wait"), "This wait pauses the auto between drives.", "auto-wait"),
    nodeClick("practice-run", "the Collect step"),
    ...choose("command", "Command", "practice-stow", "Command|Stow", autoNode("practice-run")),
    type("estimate", "Enter 0.8 in Preview estimate.", label("estimated duration"), "0.8", autoNode("practice-run"), "The estimate sets the preview time; the real command decides when it finishes.", "auto-command"),
    play("replay-auto", "auto-played", auto, "The robot drives between paths when their endpoints do not meet."),
    codeTab("setlist", auto),
  ]),
  lesson("robot-settings", "Describe the robot", "Set robot size and speed.", [
    toNav("robot", "Robot"),
    ...chooseLengthUnit("length-unit", "Length unit", "Length unit", robot),
    typeQuantity("m", "length", "Enter {value} in Length.", label("Length"), 0.7, robot, "Frame dimensions exclude bumpers."),
    typeQuantity("kg", "mass", "Enter {value} in Robot mass.", label("Mass"), 55, robot, "Mass includes battery and bumpers.", "robot-frame"),
    ...chooseLengthUnit("bumper-unit", "Front unit", "Front bumper unit", robot),
    typeQuantity("m", "bumpers", "Enter {value} in Front bumper thickness.", label("Front"), 0.09, robot, "Bumpers add to the space the robot needs.", "robot-bumper"),
    click("frame", "Click Frame.", '[aria-label="Preview dimensions"] [data-value="frame"]', robot),
    click("footprint", "Click Bumpers.", '[aria-label="Preview dimensions"] [data-value="footprint"]', robot),
    typeQuantity("m/s", "defaults", "Enter {value} in default Velocity.", label("default max velocity"), 2.5, robot, "This speed limit applies to paths using robot defaults.", "robot-limits"),
    closeDialog("close-settings"),
    home("home", robot), openPath(), play("replay-robot", "robot-played"),
  ], 21),
  lesson("packs-and-zones", "Fields and routing", "Mark where to drive and edit the field.", [
    openPath(),
    click("overlays-off", "Click Overlays.", label("Game pack overlays"), undefined, "Overlays show field obstacles; hiding them leaves routing unchanged."),
    click("overlays-on", "Click Overlays again.", label("Game pack overlays")),
    click("avoid", "Click the Avoid zone tool.", '[data-tool="avoid"]', pathContext, "Each tool on the bar places one item where the field is clicked."),
    click("place-avoid", "Click the field to place the zone.", field,
      access(pathContext, '[data-tool="avoid"]', "Click the Avoid zone tool.", '[data-tool="avoid"][aria-pressed="true"]'),
      "An Avoid zone keeps the robot out of this zone."),
    typeQuantity("m", "avoid-max-x", "Enter {value} in maximum X.", label("avoid 0 maxX"), 15, avoidZone),
    typeQuantity("m", "avoid-min-x", "Enter {value} in minimum X.", label("avoid 0 minX"), 14, avoidZone),
    typeQuantity("m", "avoid-min-y", "Enter {value} in minimum Y.", label("avoid 0 minY"), 1, avoidZone),
    typeQuantity("m", "avoid-max-y", "Enter {value} in maximum Y.", label("avoid 0 maxY"), 2, avoidZone, "", "avoid-zone"),
    select(1),
    ...choose("crossing", "crossing", "bumpLeft", "Crossing|bumpLeft", waypointSection("position", "Position"), "A crossing makes the robot drive over this terrain."),
    play("crossing-play", "crossing-played"),
    home("home"), toNav("packs", "Field"),
    click("open-pack", "Open the REBUILT practice pack.", switchItem("practice-rebuilt-2026"), access({ screen: "packs" },
      "[data-doc-switch]", "Click the game pack name.", '[data-doc-switch][aria-expanded="true"]')),
    click("toml-tab", "Click TOML.", '[role="tab"][data-value="toml"]', pack, "TOML is the text that describes this field."),
    replace("toml", 'Change the TOML name to "Practice field".', label("pack toml"), '^name\\s*=.*$', 'name = "Practice field"', '^name\\s*=\\s*"Practice field"\\s*$', packToml, "pack-edit"),
    click("reference", "Click Reference.", '[role="tab"][data-value="reference"]', pack),
    click("reference-browse", "Click Browse topics.", '.pack-reference__browse', reference),
    type("reference-search", "Type obstacle in Search reference.", label("Search reference"), "obstacle", browseReference),
    click("backdrop", "Open Image & calibration.", '[aria-controls="pack-backdrop-settings"]', pack),
    type("calibration", "Enter 10 in image calibration.", label("field left in image"), "10", backdrop, "This lines up the field picture without moving the obstacles.", "backdrop"),
  ]),
  lesson("alliance-and-origin", "Alliance and origin", "Choose a side, mirror the path and zoom.", [
    openPath(),
    click("red", `Change Alliance to ${ALLIANCE_OPTIONS.find((option) => option.value === "red")!.label}.`, '[aria-label="Alliance"] [data-value="red"]', outline, "Alliance tells Tempo which side these coordinates were drawn for.", "red-origin"),
    click("mirror", "Click Mirror.", label("Mirror left/right"), undefined, "Mirror swaps the path across the field width."),
    play("mirror-play", "mirror-played"),
    click("zoom", "Click Zoom in.", label("Zoom in"), undefined, "Zoom changes the view without moving the path."),
    click("neutral", "Click Neutral in Alliance.", '[aria-label="Alliance"] [data-value="neutral"]', outline, "Neutral keeps these coordinates on both alliances.", "neutral-origin"),
    click("odometry", "Turn Reset odometry off.", label("path reset odometry"), outline, "Reset odometry sets the robot position when the auto starts.", "reset-off"),
    codeTab("code"),
  ]),
  lesson("saved-poses", "Reuse positions", "Save a point and reuse it in another path.", [
    openPath(), select(1),
    ...choose("save", "position source", "__new", "Position source|Save waypoint", position),
    type("name", "Name the saved waypoint Pickup.", label("waypoint name"), "Pickup", position, "", "save-pose"),
    home("first-home"), openPath("tutorial-return", RETURN_PATH_NAME), { ...select(1, { ...pathContext, document: "tutorial-return" }), id: "select-return" },
    click("source-menu", "Open Position source.", label("position source"), returnPosition),
    click("link", "Choose Pickup.", '[role="option"][data-tutorial-label="Pickup"]', access(returnPosition, label("position source"), "Open Position source.", `${label("position source")}[aria-expanded="true"]`), "Both paths now use the same saved waypoint.", "link-pose"),
    home("second-home", { ...pathContext, document: "tutorial-return" }), toNav("poses", "Waypoints"),
    click("pickup", "Click Pickup in Waypoints.", '[role="option"][aria-label="Waypoint Pickup"]', poses),
    typeQuantity("m", "move", "Enter {value} in X.", label("pose x"), 8.5, pickup, "Moving Pickup, here or by dragging it on the field, moves both path endpoints.", "move-pose"),
    home("third-home", poses), { ...openPath("tutorial-return", RETURN_PATH_NAME), id: "return-again" },
    { ...select(1, { ...pathContext, document: "tutorial-return" }), id: "select-return-again" },
    ...choose("unlink", "position source", "__custom", "Position source|Custom position", returnPosition,
      "This endpoint now moves on its own."),
    typeQuantity("m", "independent-x", "Enter {value} in X.", label("waypoint x"), 9, returnPosition, "", "unlink-pose"),
    play("replay-pose", "pose-played", { ...pathContext, document: "tutorial-return" }),
  ]),
  lesson("auto-control", "Groups and decisions", "Run steps together and choose what happens next.", [
    { ...openAuto(), why: "A group holds steps that run together or in order." }, nodeClick("practice-group", "the {group.sequence} group"),
    groupType("parallel", "{group.parallel}", "These steps now run together until all finish.", "parallel-group"),
    groupType("race", "{group.race}", "The first step to finish stops the others.", "race-group"),
    groupType("deadline", "{group.deadline}"),
    ...choose("leader", "Leader", "group-wait", "Leader|Wait 1 s", autoNode("practice-group"), "When this wait ends, the group stops the other steps.", "deadline-group"),
    { ...nodeClick("practice-check", "{check.step}"), why: "A {check.step} picks steps using a condition, a true or false test." },
    ...choose("check", '[data-check="condition"]', "sensor:practice-piece", "{check.test}|Has piece", autoNode("practice-check"), "Has piece is a sensor: it reports whether the robot holds a piece.", "sensor-check"),
    { ...nodeClick("practice-nested", "the Wait sequence step"), why: "A nested auto runs another auto as one step." },
    ...choose("nested", "Nested auto", "tutorial-nested", `Auto|${NESTED_AUTO_NAME}`, autoNode("practice-nested"), `This runs ${NESTED_AUTO_NAME} as one step of the auto.`, "nested-auto"),
    nodeClick("practice-drive", "Drive"),
    openSection("auto.commands", "Waypoint commands", autoNode("practice-drive")),
    click("hook", "Click Whole drive in Waypoint commands.", label("add command to the whole drive"), driveCommands),
    ...choose("hook-leg", "waypoint", "wp:1", "Waypoint|Waypoint 1", driveHook),
    ...choose("hook-command", "command", "practice-collect", "Command|Collect", driveHook),
    ...choose("hook-at", "when", "at", "When|At", driveHook),
    ...choose("hook-progress", "at", "progress", "At|{at.progress}", driveHook),
    play("hook-play", "hook-played", { ...auto, node: "practice-drive" }),
  ]),
  lesson("robot-actions", "Commands, sensors and extensions", "Connect robot commands and sensors to an auto.", [
    toNav("library", "Library"),
    click("collect", "Click Collect in Commands.", commandRow, commands),
    type("command-link", "Enter collectPiece as its code name.", projectCodeName, "collectPiece", collect, "This name connects Collect to a command in the robot code.", "command-link"),
    click("sensors-tab", "Click Sensors.", libraryTab("sensors"), commands),
    click("piece", "Click Has piece in Sensors.", sensorRow, sensors),
    type("sensor-link", "Enter hasPiece() as its code name.", projectCodeName, "hasPiece()", piece, "", "sensor-link"),
    click("commands-tab", "Click Commands.", libraryTab("commands"), sensors),
    click("collect-again", "Click Collect in Commands.", commandRow, commands),
    ...choose("effect", "Command effect", "set", "Footprint|Extend until another command changes it", collect),
    ...choose("extension", "Extension", "inline", "Extension to use|Custom dimensions", collect),
    typeQuantity("m", "front-extension", "Enter {value} in Front extension.", label("Front extension"), 0.2, collect, "An extension adds space for a mechanism sticking out of the robot.", "extension-effect"),
    home("home", commands), openAuto(), nodeClick("practice-drive", "Drive"),
    { ...openSection("auto.ending", "Ending early", autoNode("practice-drive")), why: "These settings can end this drive before its path finishes." },
    ...choose("end-when", '[data-row="end-until"] [role="combobox"]', "sensor:practice-piece", "{end.until}|Has piece", ending, "", "drive-until"),
    type("timeout", "Enter 8 in {end.limit}.", '[data-row="end-limit"] input', "8", ending, "", "drive-limit"),
    ...choose("failure", '[data-row="end-fallback"] [role="combobox"]', "practice-stow", "{end.fallback}|Stow", ending, "Stow runs if this drive stalls or runs out of time.", "failure-policy"),
    home("home-auto", auto), openPath(), select(1),
    click("finish", "Click {arrival.finish} in Finish.", '[aria-label="waypoint transition"] [data-value="smooth"]', position),
    typeQuantity("m/s", "end-speed", "Enter {value} in {arrival.finish}.", label("end vel"), 2, position, "Watch the robot cross the endpoint without stopping."),
    click("tolerance", "Click Custom in {arrival.tolerance}.", toleranceCustom, position, "Tolerance is how close the robot must get to the waypoint."),
    typeQuantity("m", "translation", "Enter {value} in Position error.", '[data-row="arrival-tolerance"] input[aria-label$="position error"]', 0.1, tolerance),
    typeQuantity("deg", "rotation", "Enter {value} in Rotation error.", '[data-row="arrival-tolerance"] input[aria-label$="rotation error"]', 5, tolerance, "", "finish-moving"),
    play("replay-actions", "actions-played", undefined, "This preview shows motion; the robot checks the sensor during the auto."),
  ], 21),
  lesson("save-and-deploy", "Save, export and integrate", "Organize practice and back up the workspace.", [
    click("organize", "Click New path folder.", label("new path folder"), { screen: "home" }),
    type("folder-name", "Type Practice in Folder name.", label("Folder name"), "Practice", { screen: "home" }),
    click("folder-create", "Click Create folder.", '[data-tutorial="confirm-home"]', { screen: "home" }, "", "home-folder"),
    toNav("settings", "Settings"),
    click("workspace", "Click Workspace.", '[role="tab"][data-value="workspace"]', settings),
    { ...click("export", "Click Export in Workspace.", '[data-tutorial="workspace-export"]', tab(settings, "workspace", "Workspace")), action: { kind: "download" } },
    closeDialog("close-settings"), openPath(), codeTab("code"),
    replace("code-name", "Rename the Composer variable to pickupRoute.", label("path code"), '(Composer\\s+|var\\s+)\\w+(\\s*=)', '$1pickupRoute$2', '(?:Composer|var)\\s+pickupRoute\\s*=', code, "code-name"),
    click("copy", "Click Copy.", '[data-tutorial="code-copy"]', code, "Paste this code into the robot project to use this path."),
    home("home"), toNav("code", "Code"),
    click("files-tab", "Click the Code tab.", filesTab, codeHome),
    click("setup-file", "Click {file:setup}.", codeSection("setup"), codeFiles, "This is the robot config. Robot code passes it to Tempo."),
    click("copy-setup", "Click Copy.", copyFile, pieceContext("setup")),
    click("code-autos", "Click {file:autos}.", codeSection("autos"), codeFiles),
    click("copy-autos", "Click Copy.", copyFile, pieceContext("autos")),
  ], 24),
  lesson(ROBOT_PROJECT_LESSON, "Connect the robot project", "Write Tempo's code into a practice robot project.", [
    { ...toNav("settings", "Settings"), why: "Settings holds the robot project Tempo writes into." },
    click("robot-code-tab", "Click Robot code.", '[role="tab"][data-value="robot-code"]', settings,
      "Robot code holds the robot project's folder and language."),
    click("folder", "Click Choose and select PracticeRobot.", '[data-tutorial="robot-folder"]', codeSettings,
      "PracticeRobot is a practice copy of the WPILib command-based template.", "folder-chosen"),
    closeDialog("close-settings"),
    { ...toNav("code", "Code"), why: "Code shows each piece of the code Tempo generates." },
    click("setup-piece", "Click {file:setup}.", codeSection("setup"), codeFiles, "A piece with no file is shown to copy."),
    click("copy-setup", "Click Copy.", copyFile, pieceContext("setup"), "Copied code can be pasted into any class of the robot project."),
    createFile("setup", "setup-file", "Tempo writes all of a file it creates. Outside a lesson, a dialog asks for its name and folder."),
    click("autos-piece", "Click {file:autos}.", codeSection("autos"), codeFiles, "This piece holds every auto and path."),
    createFile("autos", "autos-file"),
    click("poses-piece", "Click {file:poses}.", codeSection("waypoints"), codeFiles, "Saved waypoints are constants the autos can name."),
    createFile("poses", "poses-file"),
    click("call-row", "Click Configure call.", codeSection("call"), codeFiles, "This call connects the drivetrain. It passes the config in {file:setup}."),
    click("copy-call", "Click Copy.", copyFile, codeSectionContext("call", "Configure call"), "Robot code makes this call once at startup."),
    { ...click("paste-call", "Open Drivetrain.java, paste the call inside Drivetrain(), and save.", '[data-tutorial="practice-open-file"]', codeHome,
      "Tempo never writes this file.", "drive-connected"), action: { kind: "edit-file", file: practiceFile("Drivetrain.java") } },
    home("home-written", codeHome), openPath(), select(1),
    typeQuantity("m", "move-x", "Enter {value} in X.", label("waypoint x"), 8.5, position),
    { ...codeTab("changed", codeFrom()), check: "file-changed", why: "Changed means this path differs from {file:autos}." },
    home("home-changed", codeFrom()), { ...openPath("tutorial-return", RETURN_PATH_NAME), id: "open-return" },
    { ...codeTab("same", codeFrom("tutorial-return")), check: "already-in", why: "A path that matches the file shows as one line." },
    home("home-same", codeFrom("tutorial-return")), { ...toNav("robot", "Robot"), id: "open-robot" },
    typeQuantity("kg", "mass", "Enter {value} in Robot mass.", label("Mass"), 60, robot, "The robot config Tempo writes reads Robot Configuration.", "robot-mass"),
    home("home-mass", robot), { ...toNav("code", "Code"), id: "open-code-mass" },
    { ...click("setup-tab", "Click {file:setup}.", codeSection("setup"), codeFiles,
      "Its config now has the new mass, waiting to be written."), check: "mass-in-code" },
    click("write", "Click Write in the header.", '[data-tutorial="robot-code-write"]', codeHome,
      "Write puts every waiting change into its file: the mass and the moved waypoint.", "files-written"),
    click("copy-field", "Click game.toml.", codeSection("deploy"), codeFiles, "The field copy is a file Tempo writes too."),
    click("copy-confirm", "Click Copy field.", '[data-tutorial="code-copy-field"]', codeSectionContext("deploy", "game.toml"),
      "A robot whose code loads no field reads this copy at startup.", "pack-copied"),
    { ...click("edit-file", "Open {file:autos}, change the X of its first .to(...) to 9.5, and save.", '[data-tutorial="practice-open-file"]', codeHome,
      "Tempo reads path edits in the file back into the workspace.", "read-back"), action: { kind: "edit-file", piece: "autos" } },
    click("autos-live", "Click {file:autos}.", codeSection("autos"), codeFiles),
    click("sync-live", "Turn on Live update for {file:autos}.", '[data-tutorial="sync-live-autos"] [role="switch"]', liveUpdate,
      "Live update writes each change to {file:autos} without Write.", "sync-connected"),
    home("home-live", codeHome), { ...openPath(), id: "open-live" }, { ...select(1), id: "select-live" },
    typeQuantity("m", "live-x", "Enter {value} in X.", label("waypoint x"), 9, position, "", "live-written"),
  ], 23),
  lesson("editor-tools", "Editor tools and shortcuts", "Try math inputs, Undo, colors and shortcuts.", [
    openPath(),
    openSection("limits", "Default limits", { ...pathContext, access: pathAccess() }),
    typeQuantity("m/s", "expression", "Enter {value} in default Velocity.", label("max velocity"), [measurement(4, "m/s"), " - ", measurement(0.5, "m/s")],
      { ...pathContext, access: pathAccess("limits", "Default limits") }, "The field evaluates the subtraction.", "numeric-expression"),
    select(1),
    { ...click("nudge", "Press Right Arrow on the field.", field, position), action: { kind: "key", key: "ArrowRight" } },
    click("undo", "Click Undo.", label("undo")),
    click("redo", "Click Redo.", label("redo"), undefined, "Redo puts the waypoint back where the arrow key moved it.", "keyboard-edit"),
    click("tool-waypoint", "Click the Waypoint tool.", '[data-tool="waypoint"]', pathContext, "With the Waypoint tool a click on the field adds a waypoint. W picks it too."),
    click("tool-select", "Click the Select tool.", '[data-tool="select"]', pathContext, "Select picks what a click lands on. V picks it too."),
    play("play-tools"),
    home("home"), toNav("settings", "Settings"),
    click("colors", "Click Appearance.", '[role="tab"][data-value="appearance"]', settings),
    ...choose("contrast", "Theme", "highContrast", "Theme|High contrast", colors, "These colors apply to this practice workspace.", "color-theme"),
    click("shortcuts", "Click Shortcuts.", '[role="tab"][data-value="shortcuts"]', settings),
    type("search", "Type Fit field or route in Search shortcuts.", label("Search shortcuts"), "Fit field or route", keybinds),
    click("second-chord", "Click the empty second shortcut for Fit field or route.", 'button[aria-label*="Fit field or route"][aria-label*="second shortcut"]', keybinds),
    { ...click("record-chord", "Press Ctrl+Alt+F in the highlighted shortcut.", 'button.keybinds__key--recording[data-slot="1"]', keybinds, "", "keybind"), action: { kind: "key", key: "Control+Alt+f" } },
    closeDialog("close-settings"),
  ], 21),
];
