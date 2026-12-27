"""Pairlane host driver: assembler + SPEC section 3 host-port driver.

Public API intentionally excludes ROLE/ROLEMAP helpers (no-effect host
label, deferred SPEC-removal decision): use generic register access if a
bench truly needs it.
"""

from . import isa, programs
from .host import (
    DEFAULT_SCK_HZ,
    MAX_SCK_HZ_INITIAL,
    MockTransport,
    Pairlane,
    PairlaneError,
    SerialBridgeTransport,
    SpiDevTransport,
    Transport,
)

__all__ = [
    "isa",
    "programs",
    "DEFAULT_SCK_HZ",
    "MAX_SCK_HZ_INITIAL",
    "MockTransport",
    "Pairlane",
    "PairlaneError",
    "SerialBridgeTransport",
    "SpiDevTransport",
    "Transport",
]
