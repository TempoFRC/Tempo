import { measurement, quantityText, type QuantityText } from "../../../units/measurements";
// reference topics follow `rust/core/src/field.rs` validation and shape parsing.
// examples include whole documents, tables and field fragments.

export const REFERENCE_GROUPS = ["Pack setup", "Field elements", "Shapes", "Field rules"] as const;

export interface RefKey {
  key: string;
  type: string;
  required: boolean;
  what: string;
}

export interface RefSection {
  id: string;
  label: string;
  group: typeof REFERENCE_GROUPS[number];
  title: string;
  blurb: QuantityText;
  keys?: RefKey[];
  /** insertable TOML source: a document, a table, or a shape fragment. */
  snippet: string;
  notes?: string[];
}

const ELEMENT_KEYS: RefKey[] = [
  { key: "id", type: "string", required: true, what: "Unique per alliance within its element group" },
  { key: "shape", type: '"rectangle" | "cRectangle" | "circle" | "polygon"', required: true, what: "Which geometry keys apply. See the matching shape topic for its dimensions" },
  { key: "rotationDeg", type: "number", required: false, what: "Turns the shape in place, counter-clockwise. Circles allow only 0 or no angle" },
  { key: "alliance", type: '"blue" | "red" | "neutral"', required: false, what: "Lowercase. Defaults to blue" },
  { key: "mirror", type: "boolean", required: false, what: "Blue elements mirror by default when the field has symmetry. Set `false` to keep one copy; `true` is only valid on blue elements" },
  { key: "mirrorH", type: "string", required: false, what: "Creates a copy with this id across the horizontal field centerline. Keeps x and the alliance; reflects y. Both copies inherit the alliance-mirror setting" },
  { key: "note", type: "string", required: false, what: "A description stored with the element" },
];

export const REFERENCE: RefSection[] = [
  {
    id: "shape",
    label: "Pack structure", group: "Pack setup",
    title: "The shape of a pack",
    blurb:
      "A pack is `[meta]`, then `[field]`, then any number of element blocks. Length keys ending in M are in meters; the editor also accepts In alternatives in inches. " +
      "A misspelled key in `[meta]`, `[field]`, or an obstacle is a load error rather than a silent drop.",
    snippet: `[meta]
name = "My Field"
year = 2027
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "rotational"

[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [4.0, 3.0]
maxM = [5.0, 5.0]

[[terrain]]
id = "crossing"
shape = "rectangle"
minM = [6.0, 1.0]
maxM = [7.0, 2.0]

[[regions]]
id = "scoringArea"
shape = "rectangle"
minM = [1.0, 2.0]
maxM = [3.0, 6.0]
`,
  },
  {
    id: "meta",
    label: "Pack details", group: "Pack setup",
    title: "[meta]",
    blurb: "The pack's name, season, format version, and optional field image.",
    keys: [
      { key: "name", type: "string", required: true, what: "Shown in the editor and the pack list" },
      { key: "year", type: "integer", required: true, what: "The season this geometry is for" },
      { key: "version", type: "integer", required: true, what: "The pack schema version. It is 1" },
      { key: "tempoVersion", type: "string", required: false, what: "The Tempo release it was authored against" },
      { key: "fieldImage", type: "string", required: false, what: "A backdrop to trace over: a path the app serves, or a data URL. Not a web link, which a competition network cannot reach" },
      { key: "fieldImageCorners", type: "number[]", required: false, what: "Which part of that picture is the field, as [left, top, right, bottom] in pixels from its top-left. It marks the same rectangle `lengthM` and `widthM` describe, so on a drawing showing walls it is their inner faces. Omit when the picture is only the field" },
    ],
    snippet: `[meta]
name = "My Field"
year = 2027
version = 1
tempoVersion = "1.0.0-rc.1"

# Optional backdrop.
# Field bounds are measured in image pixels.
fieldImage = "/fields/field-2026.png"
fieldImageCorners = [100, 100, 3408, 1714]
`,
  },
  {
    id: "field",
    label: "Field settings", group: "Pack setup",
    title: "[field]",
    blurb: "The playing surface, and how the red half relates to the blue half.",
    keys: [
      { key: "lengthM", type: "number > 0", required: true, what: "Field length along x. Use this or `lengthIn`" },
      { key: "widthM", type: "number > 0", required: true, what: "Field width along y. Use this or `widthIn`" },
      { key: "origin", type: '"alwaysBlue" | "fieldCenter"', required: true, what: "Where the coordinate (0, 0) is placed" },
      { key: "symmetry", type: '"rotational" | "mirror" | "none"', required: false, what: "Defaults to rotational" },
      { key: "fieldCenterM", type: "[x, y]", required: false, what: "Only for alwaysBlue. Defaults to the middle of the field" },
      { key: "lengthIn", type: "number > 0", required: false, what: "Field length in inches instead of `lengthM`" },
      { key: "widthIn", type: "number > 0", required: false, what: "Field width in inches instead of `widthM`" },
      { key: "fieldCenterIn", type: "[x, y]", required: false, what: "Field center in inches instead of `fieldCenterM`" },
    ],
    snippet: `[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [8.2705, 4.03465]

# Inches instead of meters:
# Remove the matching M line first,
# then uncomment its In line.
# lengthIn = 651.22
# widthIn = 317.689
# fieldCenterIn = [325.61, 158.8445]

# Alternative origin: replace origin above
# and omit fieldCenterM.
# origin = "fieldCenter"
`,
    notes: [
      "alwaysBlue puts the origin at the blue driver station corner, so every coordinate is positive. fieldCenter puts it in the middle, so x runs from -L/2 to +L/2.",
      "WPILib 2026 and the 2027 alphas use alwaysBlue. WPILib 2027 beta 1 and later use fieldCenter, with +X toward the blue wall.",
      "With `origin = \"fieldCenter\"` the center is (0, 0) and `fieldCenterM` is not read.",
      "Shape dimensions also accept In alternatives: for example, `centerIn` instead of `centerM`. Give one unit per measurement, never both. The editor converts inches to meters before core validation.",
    ],
  },
  {
    id: "obstacles",
    label: "Obstacles", group: "Field elements",
    title: "[[obstacles]]",
    blurb: "Permanent structure the robot must drive around. Repeat the block for each one.",
    keys: ELEMENT_KEYS,
    snippet: `[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [7.0, 3.0]
maxM = [9.5, 5.0]
rotationDeg = 15
alliance = "blue"
mirror = true
mirrorH = "hubOther"
note = "Permanent structure"
`,
    notes: ["`mirror = true` is only legal on a blue element. On a red or neutral one it is a load error rather than a no-op."],
  },
  {
    id: "terrain",
    label: "Terrain", group: "Field elements",
    title: "[[terrain]]",
    blurb: "A named zone the robot may cross. Geometry only: same keys as an obstacle, no speed or height.",
    keys: ELEMENT_KEYS,
    snippet: `[[terrain]]
id = "ramp"
shape = "rectangle"
minM = [4.0, 1.0]
maxM = [6.0, 3.0]
rotationDeg = 0
alliance = "blue"
mirror = true
mirrorH = "rampOther"
note = "Crossable terrain"
`,
  },
  {
    id: "regions",
    label: "Regions", group: "Field elements",
    title: "[[regions]]",
    blurb:
      "A named area. Without `effect` it is a label that robot code can reference. With `effect = \"avoid\"` it is a soft keep-out the planner routes around.",
    keys: [
      ...ELEMENT_KEYS,
      { key: "effect", type: '"avoid"', required: false, what: "Omit for a plain label" },
      { key: "enabled", type: "boolean", required: false, what: "Avoid regions are on by default. `false` defines it but leaves it out of the avoid set. Not read on a label" },
    ],
    snippet: `[[regions]]
id = "protected"
shape = "rectangle"
minM = [1.0, 1.0]
maxM = [3.0, 3.0]
rotationDeg = 0
alliance = "blue"
mirror = true
mirrorH = "protectedOther"
note = "Area the planner should avoid"

# Omit both lines below for a plain named region.
effect = "avoid"
enabled = true
`,
  },
  {
    id: "rectangle",
    label: "Rectangle", group: "Shapes",
    title: "Rectangle",
    blurb: "Two opposite corners. `minM` must be strictly smaller than `maxM` on both axes.",
    snippet: `shape = "rectangle"
minM = [1.0, 1.0]
maxM = [2.0, 2.0]
`,
  },
  {
    id: "circle",
    label: "Circle", group: "Shapes",
    title: "Circle",
    blurb: "A center and a radius. The radius must be positive.",
    snippet: `shape = "circle"
centerM = [8.27, 4.03]
radiusM = 0.75
`,
  },
  {
    id: "polygon",
    label: "Polygon", group: "Shapes",
    title: "Polygon",
    blurb:
      "Three or more vertices in order around the outline. The outline must not cross itself. " +
      "Concave outlines are fine and either winding direction works.",
    snippet: `shape = "polygon"
verticesM = [
  [4.0, 3.0],
  [5.0, 3.0],
  [5.0, 4.0],
  [4.0, 4.0],
]
`,
  },
  {
    id: "c-rectangle",
    label: "Centered rectangle", group: "Shapes",
    title: "cRectangle",
    blurb:
      "The same box as a rectangle, placed by its middle instead of its corners. " +
      "Nudging it moves one pair of numbers rather than four. `lengthM` runs along x " +
      "and `widthM` along y, the same sense the field's own `lengthM` and `widthM` carry.",
    keys: [
      { key: "centerM", type: "[x, y]", required: true, what: "The middle of the box, in metres" },
      { key: "lengthM", type: "number", required: true, what: "Size along x" },
      { key: "widthM", type: "number", required: true, what: "Size along y" },
    ],
    snippet: `shape = "cRectangle"
centerM = [4.655, 6.6]
lengthM = 1.21
widthM = 0.3
`,
    notes: [
      "A cRectangle accepts `centerM`, `lengthM` and `widthM`. A rectangle accepts `minM` and `maxM`. Mixing the two sets of dimensions is invalid.",
      "It saves back as a cRectangle rather than being converted to corners.",
    ],
  },
  {
    id: "rotation",
    label: "Shape rotation", group: "Shapes",
    title: "Turning a shape",
    blurb:
      "`rotationDeg` turns a shape counter-clockwise about the center of its extent. " +
      "A rotated rectangle is read as a polygon and saved as a rectangle with its angle. " +
      "Circles reject non-zero angles because rotation " +
      "does not change their shape.",
    snippet: `shape = "rectangle"
minM = [3.0, 3.0]
maxM = [6.0, 4.0]
rotationDeg = 37
`,
    notes: ["On a regular polygon, `rotationDeg` turns it about its `centerM`, where 0 puts a vertex straight up."],
  },
  {
    id: "regular-polygon",
    label: "Regular polygon", group: "Shapes",
    title: "Regular polygon",
    blurb:
      "A hexagon or an octagon written the way a CAD sketch dimensions one: how many sides, " +
      "where the centre is, and how big across. `diameterM` is the circle the edges sit on, " +
      "which the editor draws over the shape so the number and the picture agree. " +
      "`rotationDeg` is optional; at 0 a vertex points straight up, and it turns counter-clockwise.",
    keys: [
      { key: "sides", type: "integer", required: true, what: "3 to 64" },
      { key: "centerM", type: "[x, y]", required: true, what: "Metres" },
      { key: "diameterM", type: "number", required: true, what: "Across the circle the edges touch" },
      { key: "rotationDeg", type: "number", required: false, what: "Defaults to 0, a vertex straight up" },
    ],
    snippet: `shape = "polygon"
sides = 6
centerM = [8.27, 4.03]
diameterM = 1.2
rotationDeg = 30
`,
    notes: [
      "Give a polygon either `sides` or `verticesM`, never both: the two would have to agree and nothing could make them.",
      "The edges touch the circle; the corners stand outside it. For a triangle the corners are twice as far out as the flats, which is why the format names one circle instead of accepting an unlabelled diameter.",
    ],
  },
  {
    id: "bounds",
    label: "Field bounds", group: "Field rules",
    title: "Everything stays on the field",
    blurb:
      "Every shape has to fit inside the field rectangle, and so does its derived red copy. " +
      "A structure that pokes over the edge is a load error, not a warning, which is usually a unit slip: field drawings are in inches and this file is in meters.",
    snippet: `[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

# This box and its derived red copy fit the field.
# Red corners: [13.0, 5.0] to [15.0, 7.0].
[[obstacles]]
id = "inBounds"
shape = "rectangle"
minM = [1.0, 1.0]
maxM = [3.0, 3.0]
alliance = "blue"
mirror = true
`,
  },
  {
    id: "ids",
    label: "IDs & duplicates", group: "Field rules",
    title: "Ids and duplicates",
    blurb:
      "An id has to be unique per alliance within its bucket, so the same id may appear once as blue and once as red. " +
      "Labels and avoid regions share one namespace, so two `[[regions]]` on the same alliance cannot both be called protected. " +
      "Authoring a red element by hand suppresses the copy symmetry would have derived for that id.",
    snippet: `# IDs are unique per alliance and element group.
[[obstacles]]
id = "tower"
shape = "rectangle"
minM = [2.0, 2.0]
maxM = [3.0, 3.0]
alliance = "blue"

# This red shape replaces the derived copy.
[[obstacles]]
id = "tower"
shape = "rectangle"
minM = [13.0, 5.0]
maxM = [14.0, 6.0]
alliance = "red"

# Regions and obstacles have separate IDs.
[[regions]]
id = "tower"
shape = "rectangle"
minM = [1.5, 1.5]
maxM = [3.5, 3.5]
alliance = "blue"

# Do not add another blue region named tower,
# even with effect = "avoid".
`,
  },
  {
    id: "limits",
    label: "Pack limits", group: "Field rules",
    title: "Two limits worth knowing",
    blurb:
      "A pack may define at most 64 terrain zones and at most 64 avoid regions. Derived red copies count, so roughly 32 mirrored blue ones reach the cap. " +
      "A misspelled key is a load error in the editor, on every element. A pack handed straight to the core is stricter about obstacles than about terrain and regions, which ignore keys they do not know.",
    snippet: `# With rotational or mirror symmetry,
# this counts as 2 terrain zones.
# 32 distinct mirrored blue zones reach the cap.
[[terrain]]
id = "crossing01"
shape = "rectangle"
minM = [4.0, 1.0]
maxM = [5.0, 2.0]
alliance = "blue"
mirror = true

# Avoid regions have a separate 64-region cap,
# including derived copies.
[[regions]]
id = "keepOut01"
shape = "rectangle"
minM = [1.0, 1.0]
maxM = [2.0, 2.0]
alliance = "blue"
mirror = true
effect = "avoid"
enabled = true

# The editor refuses a key it does not know here.
`,
  },
  {
    id: "horizontal-mirror",
    label: "Same-alliance copies", group: "Field rules",
    title: "Mirror across the field width",
    blurb: "Add `mirrorH` to an obstacle, terrain, or region to create its opposite-width copy with a new id. H refers to the horizontal centerline: x stays fixed and y reflects across the field center. The source remains in place.",
    keys: [{ key: "mirrorH", type: "string", required: false, what: "The new copy's id, unique in the same element group and alliance" }],
    snippet: `[[terrain]]
id = "bumpLeft"
shape = "rectangle"
minM = [4.061, 4.628]
maxM = [5.19, 6.485]
mirrorH = "bumpRight"
`,
    notes: [
      "With the default `alwaysBlue` center, `y` becomes `widthM - y`. With `fieldCenter` origin, `y` becomes `-y`. An explicit `fieldCenterM` supplies the reflection axis.",
      "On a rotational field this block produces `bumpLeft` and `bumpRight` on blue, then the two red copies. With `symmetry = \"none\"` or `mirror = false`, only the two same-alliance copies remain.",
      "The copy inherits the source's `note`, `alliance`, `mirror` setting, and region `effect` and `enabled` flag. Its id works in routes like any other terrain or region id.",
      "Do not also define `bumpRight` on the same alliance. Duplicate ids are errors. Each generated terrain or avoid region counts toward its 64-element limit.",
      "Use this only where the two shapes are symmetric. Different dimensions or offsets need separate blocks.",
    ],
  },
  {
    id: "symmetry",
    label: "Alliance symmetry", group: "Field rules",
    title: "Author blue, get red",
    blurb:
      quantityText`Write only the blue half. With rotational symmetry the core rotates each blue element ${measurement(180, "deg")} about the field center; with mirror it reflects across the center line. The derived copy keeps the SAME id and takes the red alliance, so never suffix an id with _red. Ids are unique per alliance. With \`symmetry = "none"\` no copies are derived; both halves must be defined in the document.`,
    snippet: `[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
fieldCenterM = [8.0, 4.0]
symmetry = "rotational"

# Replace symmetry above to use an alternative.
# symmetry = "mirror"
# symmetry = "none"

[[obstacles]]
id = "tower"
shape = "rectangle"
minM = [2.0, 1.0]
maxM = [3.0, 2.0]
alliance = "blue"
mirror = true

# Red tower corners:
# Rotational: [13.0, 6.0] to [14.0, 7.0].
# Mirror: [13.0, 1.0] to [14.0, 2.0].
# None: no derived copy; author red explicitly.
`,
  },
];
