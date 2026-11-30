// a game pack for path item tests: one avoid region and two terrains, one
// near each leg of a path from (0, 0) to (4, 0) to (4, 4).
export const PACK_TOML = `[meta]
name = "Items"
year = 2026
version = 1
[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "none"
[[terrain]]
id = "bumpLow"
shape = "rectangle"
minM = [1.5, -0.5]
maxM = [2.5, 0.5]
[[terrain]]
id = "bumpHigh"
shape = "rectangle"
minM = [3.5, 2.5]
maxM = [4.5, 3.5]
[[regions]]
id = "protected"
shape = "rectangle"
minM = [6, 6]
maxM = [7, 7]
effect = "avoid"
`;
