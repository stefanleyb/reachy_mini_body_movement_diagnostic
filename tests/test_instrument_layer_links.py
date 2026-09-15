"""The instrument shims are links into the daemon-layer catalog, not copies.

``instrument/expose_targets.py``, ``verify_overlay.py`` and ``check_targets.py``
are symbolic links to the ``movement-diagnostics`` layer in the daemon-layer
repository, so the file this tool deploys and the file the layer manager
installs can never drift apart. ``instrument/manage.sh`` reads them through
``${HERE}/<name>``, which means a broken link fails part-way through a robot
deployment rather than up front.

This repository therefore does not stand alone: it expects the daemon-layer
repository as a sibling (the workspace layout, or ``REACHY_LAYER_CATALOG_DIR``).
These checks make that dependency fail loudly and locally instead.
"""

from __future__ import annotations

import hashlib
import json
import os
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
INSTRUMENT = ROOT / "instrument"
CATALOG_DIR = Path(
    os.environ.get(
        "REACHY_LAYER_CATALOG_DIR",
        ROOT.parent.parent / "platform" / "reachy_mini_daemon_layers",
    )
)

LINKED_FILES = ("expose_targets.py", "verify_overlay.py", "check_targets.py")


class InstrumentLayerLinkTest(unittest.TestCase):
    def test_each_shim_is_a_link_that_resolves(self) -> None:
        for name in LINKED_FILES:
            path = INSTRUMENT / name
            self.assertTrue(
                path.is_symlink(),
                f"{name} should be a link into the layer catalog, not a copy",
            )
            self.assertTrue(
                path.exists(),
                f"{name} is a dangling link -> {os.readlink(path)}; this repository "
                "needs the daemon-layer repository as a sibling, or "
                "REACHY_LAYER_CATALOG_DIR pointing at it",
            )

    def test_each_shim_points_into_the_movement_diagnostics_layer(self) -> None:
        expected = (CATALOG_DIR / "layers" / "movement_diagnostics").resolve()
        for name in LINKED_FILES:
            self.assertEqual(
                (INSTRUMENT / name).resolve().parent, expected,
                f"{name} does not resolve into the movement-diagnostics layer",
            )

    def test_linked_content_matches_the_recorded_catalog_hashes(self) -> None:
        catalog = json.loads((CATALOG_DIR / "layers.json").read_text())
        layer = next(entry for entry in catalog["layers"]
                     if entry["name"] == "movement-diagnostics")
        for name in LINKED_FILES:
            want = layer["sha256"].get(name)
            self.assertIsNotNone(want, f"{name} has no hash in the catalog")
            got = hashlib.sha256((INSTRUMENT / name).read_bytes()).hexdigest()
            self.assertEqual(got, want, f"{name} does not match the catalog hash")


if __name__ == "__main__":
    unittest.main()
