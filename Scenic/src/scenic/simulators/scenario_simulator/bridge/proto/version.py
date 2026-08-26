"""Schema version helpers for the Scenic-SS2 bridge protocol."""

from __future__ import annotations

from pathlib import Path


_VERSION_FILE = Path(__file__).with_name("scenic_api_schema.version")


def load_schema_version() -> str:
    """Return the authoritative Scenic API schema version string."""
    return _VERSION_FILE.read_text(encoding="utf-8").strip()


SCENIC_API_SCHEMA_VERSION = load_schema_version()
