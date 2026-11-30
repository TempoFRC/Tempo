"""Registry validation and season stability under additions and reordering."""

import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location("bundled", Path(__file__).with_name("sync-bundled-pack.py"))
bundled = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bundled)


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
                (self.fields / f"{name}.toml").write_text("pack")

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

    def test_cpp_embedding_preserves_whitespace_quotes_and_line_endings(self):
        for ending in ["", "\n", "\r\n"]:
            for text in ['name = "Game"', 'path = "C:\\\\field"', 'minM = [0, 0] ', 'name = "Jeu été"']:
                original = text + ending
                emitted = bundled.cpp_literal(original)
                self.assertEqual(original, "".join(json.loads(line) for line in emitted.splitlines()))
