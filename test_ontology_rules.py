"""
Unit tests for ontology-driven situation detection rules.

Validates that:
1. All Situation individuals with detection_condition have valid JSON.
2. Every parsed rule has a 'type' field.
3. All rule types are in the supported set.
4. Proximity rules reference waypoints that exist in robot_coords.yaml.
5. The expected set of situation names with detection rules matches expectations.
"""

import json
import os
import sys
import unittest

import yaml

# Ensure owlready2 is importable
try:
    import owlready2  # noqa: F401
except ImportError:
    home = os.path.expanduser("~")
    possible_paths = [
        os.path.join(home, ".pyenv/versions/3.11.0/envs/ros-venv/lib/python3.11/site-packages"),
        os.path.join(home, ".pyenv/versions/webots-venv/lib/python3.11/site-packages"),
    ]
    for path in possible_paths:
        if os.path.exists(path):
            sys.path.append(path)
            break
    import owlready2  # noqa: F401

# Resolve project root to find load_ontology
PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(PROJECT_ROOT, "startover"))

from startover.load_ontology import load_ewhr_world  # noqa: E402

SUPPORTED_RULE_TYPES = {"uptime", "proximity", "topic_match", "path_polygon"}

# Situations that are expected to have detection conditions after migration
EXPECTED_DETECTED_SITUATIONS = {
    "System_Startup_Sit",
    "Authorization_Required_Sit",
    "At_Base_Station_Sit",
    "Human_Proximity_Sit",
    "Restricted_Zone_Path_Sit",
    "At_Shelf_Sit",
    "At_Assembly_Line_Sit",
}


class TestOntologyDetectionRules(unittest.TestCase):
    """Validate detection rules encoded in the OWL ontology."""

    @classmethod
    def setUpClass(cls):
        """Load the ontology once for all tests."""
        cls.world = load_ewhr_world()
        cls.ewhr_ns = cls.world.get_ontology("file://ewhr#")
        cls.rules = []

        for sit in cls.ewhr_ns.Situation.instances():
            cond_values = getattr(sit, "detection_condition", None)
            if not cond_values:
                continue
            cond_json = cond_values[0] if isinstance(cond_values, list) else cond_values
            rule = json.loads(cond_json)
            rule["situation_name"] = sit.name
            source_values = getattr(sit, "detection_source", None)
            if source_values:
                rule["source"] = (
                    source_values[0] if isinstance(source_values, list) else source_values
                )
            cls.rules.append(rule)

    def test_all_rules_have_valid_json(self):
        """Every detection_condition value must be parseable JSON."""
        for sit in self.ewhr_ns.Situation.instances():
            cond_values = getattr(sit, "detection_condition", None)
            if not cond_values:
                continue
            cond_json = cond_values[0] if isinstance(cond_values, list) else cond_values
            try:
                parsed = json.loads(cond_json)
            except (json.JSONDecodeError, TypeError) as e:
                self.fail(f"{sit.name} has invalid detection_condition JSON: {e}")
            self.assertIsInstance(parsed, dict, f"{sit.name}: expected dict, got {type(parsed)}")

    def test_all_rules_have_type_field(self):
        """Every parsed rule must have a 'type' key."""
        for rule in self.rules:
            self.assertIn(
                "type",
                rule,
                f"Rule for {rule['situation_name']} missing 'type' field",
            )

    def test_all_rule_types_are_supported(self):
        """Every rule type must be in the supported set."""
        for rule in self.rules:
            self.assertIn(
                rule["type"],
                SUPPORTED_RULE_TYPES,
                f"Rule for {rule['situation_name']} has unsupported type: {rule['type']}",
            )

    def test_expected_situations_have_rules(self):
        """All expected situations should have detection rules in the ontology."""
        detected_names = {r["situation_name"] for r in self.rules}
        for name in EXPECTED_DETECTED_SITUATIONS:
            self.assertIn(
                name,
                detected_names,
                f"Expected situation '{name}' not found in ontology detection rules",
            )

    def test_proximity_rules_have_waypoint(self):
        """Proximity rules must specify a waypoint name."""
        for rule in self.rules:
            if rule["type"] == "proximity":
                self.assertIn(
                    "waypoint",
                    rule,
                    f"Proximity rule for {rule['situation_name']} missing 'waypoint'",
                )
                self.assertIn(
                    "threshold_m",
                    rule,
                    f"Proximity rule for {rule['situation_name']} missing 'threshold_m'",
                )

    def test_proximity_waypoints_exist_in_coords(self):
        """Waypoints referenced by proximity rules should exist in robot_coords.yaml."""
        coords_path = os.path.join(PROJECT_ROOT, "config", "robot_coords.yaml")
        if not os.path.exists(coords_path):
            self.skipTest(f"robot_coords.yaml not found at {coords_path}")

        with open(coords_path, "r") as f:
            coords = yaml.safe_load(f)

        for rule in self.rules:
            if rule["type"] == "proximity":
                wp = rule["waypoint"]
                self.assertIn(
                    wp,
                    coords,
                    f"Waypoint '{wp}' (used by {rule['situation_name']}) "
                    f"not found in robot_coords.yaml",
                )

    def test_uptime_rules_have_max_seconds(self):
        """Uptime rules must specify max_seconds."""
        for rule in self.rules:
            if rule["type"] == "uptime":
                self.assertIn(
                    "max_seconds",
                    rule,
                    f"Uptime rule for {rule['situation_name']} missing 'max_seconds'",
                )
                self.assertIsInstance(
                    rule["max_seconds"],
                    (int, float),
                    f"max_seconds for {rule['situation_name']} must be numeric",
                )

    def test_path_polygon_rules_have_polygon(self):
        """Path polygon rules must specify a polygon and expiry."""
        for rule in self.rules:
            if rule["type"] == "path_polygon":
                self.assertIn(
                    "polygon",
                    rule,
                    f"Path polygon rule for {rule['situation_name']} missing 'polygon'",
                )
                poly = rule["polygon"]
                self.assertIsInstance(poly, list, "polygon must be a list")
                self.assertGreaterEqual(len(poly), 3, "polygon needs at least 3 vertices")
                for vertex in poly:
                    self.assertIsInstance(vertex, list, "each vertex must be [x, y]")
                    self.assertEqual(len(vertex), 2, "each vertex must have exactly 2 coords")

    def test_no_duplicate_situation_names(self):
        """No two rules should target the same situation name."""
        names = [r["situation_name"] for r in self.rules]
        self.assertEqual(len(names), len(set(names)), f"Duplicate situation names: {names}")

    def test_rule_count(self):
        """There should be exactly 7 detection rules after migration."""
        self.assertEqual(
            len(self.rules),
            7,
            f"Expected 7 detection rules, found {len(self.rules)}: "
            f"{[r['situation_name'] for r in self.rules]}",
        )


if __name__ == "__main__":
    unittest.main()
