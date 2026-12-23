"""Parameters in three layers (doc 55 参1): defaults → site → run; the site layer itself (参3)."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP / "src"))

from params import Params   # noqa: E402
from params import compute  # noqa: E402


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


class ComputeSectionsTest(unittest.TestCase):
    """doc 55 参5: perception.json and execution.json are reachable and one threshold can be set for one run."""

    def tearDown(self):
        compute.use()                     # back to the files

    def test_the_two_files_supply_the_modules_thresholds(self):
        self.assertIn("det_merge_cm", compute.perception("blocks"))
        self.assertIn("settle_tries", compute.execution("correct"))

    def test_a_run_can_change_one_threshold(self):
        compute.use(values={"perception.blocks.det_min_conf": 0.9})
        self.assertEqual(compute.perception("blocks")["det_min_conf"], 0.9)
        compute.use()
        self.assertEqual(compute.perception("blocks")["det_min_conf"], 0.4)

    def test_the_hash_follows_a_changed_threshold(self):
        before = compute.current().hash()
        compute.use(values={"perception.blocks.det_min_conf": 0.9})
        self.assertNotEqual(compute.current().hash(), before)


class SiteFileTest(unittest.TestCase):
    """参3: the site layer holds this arm's values, each with its reason, and nothing else carries them."""

    def test_every_site_entry_carries_its_value_reason_date_and_status(self):
        tree = json.loads((APP / "config" / "site" / "lab.json").read_text(encoding="utf-8"))
        leaves = []

        def walk(node, key):
            if isinstance(node, dict) and "value" in node:
                leaves.append((key, node))
            elif isinstance(node, dict):
                for k, v in node.items():
                    if not k.startswith("_"):
                        walk(v, f"{key}.{k}" if key else k)

        walk(tree, "")
        self.assertTrue(leaves)
        for key, node in leaves:
            self.assertLessEqual(set(node), {"value", "note", "date", "status"}, key)
            self.assertTrue(node.get("note"), key)
            self.assertRegex(node.get("date", ""), r"^\d{4}-\d{2}-\d{2}$", key)
            self.assertTrue(node.get("status"), key)

    def test_the_j5_range_is_decided_by_the_site_file(self):
        from params import compute
        compute.use()
        self.assertEqual(compute.j5_verified(), (90.0, 175.0))
        self.assertEqual(compute.current().explain("machine.j5_verified_deg")["layer"], "site")

    def test_the_two_places_that_had_their_own_number_read_the_same_one(self):
        from hardware import motion as MO
        from planning import config as C
        from params import compute
        self.assertEqual(tuple(MO.REACH[5]), C.J5_VERIFIED)
        self.assertEqual(tuple(MO.REACH[5]), compute.j5_verified())


class SiteDeployTest(unittest.TestCase):
    """参3: a redeploy keeps the board's site parameters, and the board check reports them."""

    def test_both_deploy_scripts_put_the_board_site_copy_back(self):
        for name in ("deploy.sh", "hardware_deploy.sh"):
            text = (APP / "scripts" / name).read_text(encoding="utf-8")
            self.assertIn("config/site", text, name)
            self.assertIn("site.keep", text, name)

    def test_board_check_reports_the_hashes_both_sides_compare(self):
        sys.path.insert(0, str(APP / "scripts"))
        try:
            import board_check
        finally:
            sys.path.remove(str(APP / "scripts"))
        got = board_check.params_report()
        self.assertEqual(set(got["files"]), set(board_check.PARAM_FILES))
        self.assertTrue(got["files"]["config/site/lab.json"])
        self.assertEqual(got["j5_verified_deg"], [90.0, 175.0])


if __name__ == "__main__":
    unittest.main()
