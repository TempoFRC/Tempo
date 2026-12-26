"""Registry validation and season stability under additions and reordering."""

import importlib.util
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import tomllib
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location("bundled", Path(__file__).with_name("sync-bundled-pack.py"))
bundled = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bundled)


PACK = """[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [4.03, 3.5]
maxM = [5.225, 4.0]
"""


class RegistryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.fields = self.root / "assets/fields"
        self.fields.mkdir(parents=True)

    def write(self, rows, defaults="2026=rebuilt-2026\n2027=latest\n"):
        (self.fields / "manifest.tsv").write_text("\n".join(rows) + "\n")
        (self.fields / "DEFAULT").write_text(defaults)
        for line in rows:
            name = line.split("\t")[0]
            if "/" not in name:
                (self.fields / f"{name}.toml").write_text(PACK)

    def test_adding_games_preserves_pinned_seasons_and_moves_latest(self):
        original = "rebuilt-2026\tREBUILT\t2026"
        for year in range(2020, 2031):
            added = f"game-{year}\tGame\t{year}"
            for rows in ([original, added], [added, original]):
                self.write(rows)
                if year == 2026:
                    with self.assertRaisesRegex(ValueError, "ambiguous latest"):
                        bundled.registry(self.root)
                else:
                    _, defaults = bundled.registry(self.root)
                    self.assertEqual(defaults[2026], "rebuilt-2026")
                    self.assertEqual(defaults[2027], f"game-{year}" if year == 2027 else "rebuilt-2026")

    def test_registry_rejects_duplicate_ids_missing_sources_and_unsafe_ids(self):
        for rows in (["same\tA\t2026", "same\tB\t2027"], ["../escape\tBad\t2026"], ["bad_id\tBad\t2026"],
                     ["game-2026\tGame\t2026", "game2026\tGame\t2026"]):
            self.write(rows)
            with self.assertRaises(ValueError):
                bundled.registry(self.root)
        self.write(["rebuilt-2026\tREBUILT\t2026"])
        (self.fields / "rebuilt-2026.toml").unlink()
        with self.assertRaisesRegex(ValueError, "missing bundled pack"):
            bundled.registry(self.root)

    def test_unknown_and_duplicate_artifact_defaults_fail(self):
        for defaults in ("2026=unknown\n", "2026=rebuilt-2026\n2026=rebuilt-2026\n", "", "2019=latest\n"):
            self.write(["rebuilt-2026\tREBUILT\t2026"], defaults)
            with self.assertRaises(ValueError):
                bundled.registry(self.root)

    def test_generated_bindings_include_every_game_and_resolve_each_artifact_year(self):
        self.write(["rebuilt-2026\tREBUILT\t2026", "new-game-2027\tNew Game\t2027"])
        tracked = "assets/fields/rebuilt-2026.toml\nassets/fields/new-game-2027.toml\n"
        with patch.object(bundled.subprocess, "check_output", return_value=tracked):
            outputs = bundled.generated(self.root)
        for path in ["java/src/main/java/com/tempo/GamePacks.java", "python/tempo/game_packs.py",
                     "cpp/include/tempo/GamePacks.h", "gui/web/src/features/packs/bundledData.ts"]:
            for pack in ["rebuilt-2026", "new-game-2027"]:
                self.assertIn(pack, outputs[path])
        self.assertIn("2027: 'new-game-2027'", outputs["python/tempo/_pack_defaults.py"])
        self.assertIn("TEMPO_PACK_YEAR == 2027\ninline constexpr auto kDefaultPack = GamePacks::kNewGame2027",
                      outputs["cpp/src/internal/BundledPacks.h"])

    def test_every_pack_is_bundled_in_both_frames(self):
        self.write(["rebuilt-2026\tREBUILT\t2026"])
        tracked = "assets/fields/rebuilt-2026.toml\n"
        with patch.object(bundled.subprocess, "check_output", return_value=tracked):
            outputs = bundled.generated(self.root)
            center = outputs["assets/fields/center/rebuilt-2026.toml"]
            self.assertIn('origin = "fieldCenter"', center)
            self.assertIn("minM = [2.775, 0]\nmaxM = [3.97, 0.5]\n", center)
            self.assertEqual(outputs["python/tempo/packs/center/rebuilt-2026.toml"], center)
            self.assertEqual(outputs["python/tempo/packs/rebuilt-2026.toml"], PACK)
            header = outputs["cpp/src/internal/BundledPacks.h"]
            split = header.index("\n#else\n")
            self.assertIn("#if TEMPO_PACK_CENTER\n", header[:split])
            self.assertIn("fieldCenter", header[:split])
            self.assertIn("alwaysBlue", header[split:])
            (self.fields / "rebuilt-2026.toml").write_text(center)
            with self.assertRaisesRegex(ValueError, "must use the corner frame"):
                bundled.generated(self.root)

    def test_turning_a_pack_twice_restores_every_number(self):
        numbers = re.compile(r"-?[0-9]+(?:\.[0-9]+)?")
        for path in sorted((bundled.ROOT / "assets/fields").glob("*.toml")):
            text = path.read_text(encoding="utf-8")
            back = bundled.turn_pack(bundled.turn_pack(text))
            self.assertEqual([float(n) for n in numbers.findall(back)], [float(n) for n in numbers.findall(text)])
            self.assertEqual(re.sub(numbers, "", back).split(), re.sub(numbers, "", text).split())

    def test_packs_generate_without_tomllib(self):
        # the Linux desktop build runs the generator on Python 3.10, which has no tomllib.
        script = Path(__file__).with_name("sync-bundled-pack.py")
        code = ("import runpy, sys; sys.modules['tomllib'] = None; "
                f"sys.path.insert(0, {str(script.parent)!r}); sys.argv = [{str(script)!r}, '--check']; "
                f"runpy.run_path({str(script)!r}, run_name='__main__')")
        done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stderr)

    def test_a_pack_with_no_turned_copy_is_refused(self):
        for old, new, message in (
                ('origin = "alwaysBlue"', 'origin = "corner"', "must set origin"),
                ('origin = "alwaysBlue"\n', 'origin = "alwaysBlue"\nfieldCenterM = [8.1, 4.0]\n', "fieldCenterM"),
                ("maxM = [5.225, 4.0]\n", "", "maxM must follow minM"),
                ("maxM = [5.225, 4.0]\n", "maxM = [5.225, 4.0]\nsides = 5\n", "odd number of sides")):
            with self.assertRaisesRegex(ValueError, message):
                bundled.turn_pack(PACK.replace(old, new))

    def test_a_coordinate_the_turn_would_miss_is_refused(self):
        circle = '\n[[obstacles]]\nid = "post"\nshape = "circle"\nradiusM = 0.1\n'
        for point in ("centerM = [1.0, 2.0,]", "centerM = [1e0, 2.0]", "centerM = [+1.0, 2.0]",
                      "centerM = [\n  1.0,\n  2.0,\n]", "centerIn = [40.0, 80.0]",
                      "verticesM = [[1.0, 2.0], [2.0, 2.0], [2.0, 3.0,]]"):
            with self.subTest(point=point), self.assertRaisesRegex(ValueError, "'post': cannot turn"):
                bundled.turn_pack(PACK + circle + point + "\n")
        with self.assertRaisesRegex(ValueError, "'hub': cannot turn"):
            bundled.turn_pack(PACK.replace("minM", '"minM"').replace("maxM", '"maxM"'))
        self.assertIn("centerM = [7, 2]", bundled.turn_pack(PACK + circle + "centerM = [1.0, 2.0]\n"))

    def test_cpp_embedding_preserves_whitespace_quotes_and_line_endings(self):
        for ending in ["", "\n", "\r\n"]:
            for text in ['name = "Game"', 'path = "C:\\\\field"', 'minM = [0, 0] ', 'name = "Jeu été"']:
                original = text + ending
                emitted = bundled.cpp_literal(original)
                self.assertEqual(original, "".join(json.loads(line) for line in emitted.splitlines()))


class WpilibFrameTests(unittest.TestCase):
    """the center packs against the AprilTags in WPILib 2027 beta 1's own field files
    (fields/src/main/native/resources/org/wpilib/fields/frc in allwpilib v2027.1-1.0-beta)."""

    #: x and y of the tags on the blue alliance's structures.
    HUB_TAGS = {18: (3.6449, 0.6033), 20: (3.0413, -0.0001), 21: (3.6449, -0.6035),
                24: (4.0005, -0.6035), 26: (4.2486, -0.0001), 27: (4.0005, 0.6033)}
    REEF_TAGS = {17: (4.7001, 0.7197), 18: (5.1164, 0.0001), 19: (4.7001, -0.7195),
                 20: (3.8693, -0.7195), 21: (3.4530, 0.0001), 22: (3.8693, 0.7197)}
    STAGE_TAGS = {14: (2.9497, 0.0004), 15: (3.6292, -0.3928), 16: (3.6292, 0.3923)}

    def element(self, pack, name):
        path = Path(__file__).resolve().parents[2] / "assets/fields/center" / f"{pack}.toml"
        doc = tomllib.loads(path.read_text(encoding="utf-8"))
        return next(e for kind in ("obstacles", "terrain") for e in doc.get(kind, ())
                    if e["id"] == name)

    def test_the_blue_hub_is_bounded_by_its_tags(self):
        hub = self.element("rebuilt-2026", "hub")
        for axis in (0, 1):
            at = [tag[axis] for tag in self.HUB_TAGS.values()]
            self.assertAlmostEqual(hub["minM"][axis], min(at), delta=0.02)
            self.assertAlmostEqual(hub["maxM"][axis], max(at), delta=0.02)

    def test_the_blue_reef_is_centered_among_its_tags(self):
        reef = self.element("reefscape-2025", "reef")
        for axis in (0, 1):
            mean = sum(tag[axis] for tag in self.REEF_TAGS.values()) / len(self.REEF_TAGS)
            self.assertAlmostEqual(reef["centerM"][axis], mean, delta=0.005)

    def test_the_blue_stage_holds_its_tags(self):
        outline = self.element("crescendo-2024", "stage")["verticesM"]
        for axis in (0, 1):
            low, high = min(v[axis] for v in outline), max(v[axis] for v in outline)
            for tag in self.STAGE_TAGS.values():
                self.assertTrue(low < tag[axis] < high, tag)
