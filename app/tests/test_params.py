"""Parameters in three layers (doc 55 参1): defaults → site → run."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from params import Params   # noqa: E402


class LayerOrderTest(unittest.TestCase):
    def test_site_overrides_default_and_run_overrides_both(self):
        p = Params(defaults={"execution.settle.tolerance_deg": 1.0,
                             "execution.settle.tries": 2},
                   overrides={"execution.settle.tolerance_deg": 1.5})
        self.assertEqual(p["execution.settle.tolerance_deg"], 1.5)
        self.assertEqual(p["execution.settle.tries"], 2)

    def test_nested_dicts_become_dotted_keys(self):
        p = Params(defaults={"speed": {"min": 3, "max": 40, "default": 20}})
        self.assertEqual(p.all(), {"speed.min": 3, "speed.max": 40, "speed.default": 20})

    def test_a_misspelt_name_in_a_override_is_refused(self):
        with self.assertRaises(KeyError):
            Params(defaults={"execution.settle.tries": 2}, overrides={"execution.settel.tries": 3})

    def test_unknown_name_without_a_default_raises(self):
        p = Params(defaults={"a.b": 1})
        with self.assertRaises(KeyError):
            p["a.c"]
        self.assertEqual(p.get("a.c", 7), 7)


class ExplainTest(unittest.TestCase):
    def test_a_value_can_carry_its_reason(self):
        p = Params(defaults={"J5_max_deg": {"value": 175, "note": "182 会停转", "date": "2026-12-03"}})
        got = p.explain("J5_max_deg")
        self.assertEqual(got["value"], 175)
        self.assertEqual(got["note"], "182 会停转")
        self.assertEqual(got["date"], "2026-12-03")
        self.assertEqual(got["layer"], "default")

    def test_explain_says_which_layer_and_file_decided(self):
        with tempfile.TemporaryDirectory() as tmp:
            site = Path(tmp) / "lab.json"
            site.write_text(json.dumps({"arm": {"J5_max_deg": {"value": 175, "note": "板上现值"}}}), encoding="utf-8")
            p = Params(defaults={"arm.J5_max_deg": 170, "arm.J1_max_deg": 180}, site=site)
        self.assertEqual(p["arm.J5_max_deg"], 175)
        self.assertEqual(p.explain("arm.J5_max_deg")["layer"], "site")
        self.assertEqual(p.explain("arm.J5_max_deg")["file"], str(site))
        self.assertEqual(p["arm.J1_max_deg"], 180)
        self.assertEqual(p.explain("arm.J1_max_deg")["layer"], "default")
        self.assertEqual(p.by_layer(), {"default": ["arm.J1_max_deg"], "site": ["arm.J5_max_deg"]})

    def test_json_files_become_namespaces_by_file_name(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "execution.json"
            f.write_text(json.dumps({"settle": {"tolerance_deg": 1.0}}), encoding="utf-8")
            p = Params(defaults=[f])
        self.assertEqual(p["execution.settle.tolerance_deg"], 1.0)


class HashTest(unittest.TestCase):
    def test_the_same_values_hash_the_same_whatever_the_layer(self):
        a = Params(defaults={"x": 1})
        b = Params(defaults={"x": 2}, overrides={"x": 1})
        self.assertEqual(a.all(), b.all())
        self.assertEqual(a.hash(), b.hash())

    def test_a_different_value_hashes_differently(self):
        self.assertNotEqual(Params(defaults={"x": 1}).hash(), Params(defaults={"x": 2}).hash())


if __name__ == "__main__":
    unittest.main()
