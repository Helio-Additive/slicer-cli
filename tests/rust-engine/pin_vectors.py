"""The recorded expectations of the pin a run answers for.

slicer_cli-rust follows Bambu Studio 02.09.02.65 (7aff212) and can still give the answers of 02.09.01.70 (56a57d0):
every change the newer pin brought sits behind a gate PIN_7AFF212_<AREA> (crates/libslic3r/src/lib.rs,
PIN_7AFF212_GATES), on unless its variable is "0". A test whose expectations are recorded from slicer_cli keeps one
file for each pin: `<name>.json` from slicer_cli of 7aff212 and `<name>_pin_56a57d0.json` from slicer_cli of
56a57d0. `pin_vectors` answers the second when the gate it is asked about is off, for a check and for --record alike.
A whole G-code depends on every one of the gates; the version gate stands for them here (the file's first lines name
the version), so such a test is run with all of them on or with all of them off.
"""
import os
from pathlib import Path

OLD_PIN = "56a57d0"


def pin_vectors(path, gate="PIN_7AFF212_VERSION"):
    path = Path(path)
    if os.environ.get(gate) == "0":
        return path.with_name(f"{path.stem}_pin_{OLD_PIN}{path.suffix}")
    return path


def pin_value(new, old, gate="PIN_7AFF212_VERSION"):
    """An expectation written in the test itself: `new` from slicer_cli of 7aff212, `old` from slicer_cli of 56a57d0."""
    return old if os.environ.get(gate) == "0" else new
