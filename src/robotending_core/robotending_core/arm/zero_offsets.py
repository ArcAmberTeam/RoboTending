"""Atomic storage for the physical arm's software joint zero offsets."""

import json
import math
import os
from pathlib import Path
import tempfile


MAX_ZERO_OFFSET_RAD = math.radians(5)


class JointZeroOffsets:
    def __init__(self, path, names):
        self.path = Path(path)
        self.names = tuple(names)
        self.current = (0.0,) * len(self.names)
        self.previous = None
        if self.path.exists():
            document = json.loads(self.path.read_text(encoding="utf-8"))
            if not isinstance(document, dict) or document.get("version") != 1:
                raise ValueError(f"Unsupported joint zero offset file: {self.path}")
            self.current = self.read_values(document.get("offsets_rad"))
            previous = document.get("previous_offsets_rad")
            if previous is not None:
                self.previous = self.read_values(previous)

    def read_values(self, values):
        if not isinstance(values, dict) or values.keys() != set(self.names):
            raise ValueError("Zero offset file must specify all six arm joints")
        return self.checked(values[name] for name in self.names)

    def checked(self, values):
        values = tuple(values)
        if len(values) != len(self.names) or any(
            type(value) not in (float, int) or not math.isfinite(value)
            or abs(value) > MAX_ZERO_OFFSET_RAD
            for value in values
        ):
            raise ValueError("Each software zero offset must be finite and within ±5 degrees")
        return tuple(map(float, values))

    def calibrate(self, measured, indices):
        offsets = list(self.current)
        for index in indices:
            offsets[index] = measured[index]
        offsets = self.checked(offsets)
        self.write(offsets, self.current)

    def undo(self):
        if self.previous is None:
            raise ValueError("No previous zero calibration is available")
        self.write(self.previous, None)

    def write(self, offsets, previous):
        document = {
            "version": 1,
            "offsets_rad": dict(zip(self.names, offsets, strict=True)),
            "previous_offsets_rad": None if previous is None else dict(zip(self.names, previous, strict=True)),
        }
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=self.path.parent, prefix=".joint-zero-", delete=False,
            ) as output:
                temporary = Path(output.name)
                json.dump(document, output, indent=2, allow_nan=False)
                output.write("\n")
                output.flush()
                os.fsync(output.fileno())
            os.replace(temporary, self.path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        self.current, self.previous = offsets, previous
