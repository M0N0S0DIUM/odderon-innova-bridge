"""Read the versioned diagnostic contract used by the host and firmware build."""
from dataclasses import dataclass
from pathlib import Path
import json

CONTRACT = json.loads(Path(__file__).with_suffix(".json").read_text())
SCHEMA_VERSION = CONTRACT["schema_version"]
(UNTESTED, RESPONDED, PRESENT, EMPTY, UNSUPPORTED, REJECTED, TIMEOUT, RESTRICTED, ERROR) = CONTRACT["status"]
STATUS_BITS = tuple(CONTRACT["status_bits"])

TIMING_LIMITS = {
    "p2_ms": (50, 3000), "p2_star_ms": (100, 10000), "n_cr_ms": (50, 3000),
    "deadline_ms": (100, 15000), "block_size": (1, 32),
    "stmin_ms": (5, 127), "max_pending": (1, 32),
}


@dataclass(frozen=True)
class Timing:
    p2_ms: int
    p2_star_ms: int
    n_cr_ms: int
    deadline_ms: int
    block_size: int
    stmin_ms: int
    max_pending: int

    @classmethod
    def from_profile(cls, overrides=None):
        if overrides is not None and not isinstance(overrides, dict):
            raise ValueError("Diagnostic timing must be a JSON object")
        values = CONTRACT["timing"] | (overrides or {})
        if values.keys() != TIMING_LIMITS.keys():
            raise ValueError("Unknown diagnostic timing key")
        for key, (low, high) in TIMING_LIMITS.items():
            if type(values[key]) is not int or not low <= values[key] <= high:
                raise ValueError(f"{key} must be an integer from {low} to {high}")
        if max(values[key] for key in ("p2_ms", "p2_star_ms", "n_cr_ms")) > values["deadline_ms"]:
            raise ValueError("Transaction deadline must cover the individual timing windows")
        return cls(**values)


DEFAULT_TIMING = Timing.from_profile()
