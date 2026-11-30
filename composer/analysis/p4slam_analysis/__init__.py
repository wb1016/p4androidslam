"""Session-format ingest, clock alignment, resampling, and quality analysis.

The package consumes the raw session written by the phone and the P4 recorder
and produces the artifacts the composer front-end and dataset consumers need.
"""

from .clocks import ClockFit, ClockModel, fit_clock
from .sync import AcousticSync, AcousticTie, acoustic_ties, estimate_offset

__all__ = [
    "AcousticSync",
    "AcousticTie",
    "ClockFit",
    "ClockModel",
    "acoustic_ties",
    "estimate_offset",
    "fit_clock",
]
