"""The pinned list of traces in ``configs/traces/manifest.yaml``.

Every trace is identified by the SHA-256 of its own bytes. A trace that comes
out of an archive also pins the archive, and one with a committed copy names
it, so an offline run can use exactly the same file.
"""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Annotated, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, StringConstraints, model_validator

REPO_ROOT = Path(__file__).resolve().parents[3]
MANIFEST_PATH = REPO_ROOT / "configs" / "traces" / "manifest.yaml"
SAMPLE_DIR = REPO_ROOT / "harness" / "tests" / "fixtures" / "traces"

UNCONFIRMED = "unconfirmed"

Sha256 = Annotated[str, StringConstraints(pattern=r"^[0-9a-f]{64}$")]
TraceId = Annotated[str, StringConstraints(pattern=r"^[a-z0-9]+(-[a-z0-9]+)*$")]
Text = Annotated[str, StringConstraints(min_length=1, strip_whitespace=True)]


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class Trace(_Strict):
    """A public trace that is downloaded, or committed as a sample."""

    id: TraceId
    kind: Literal["mahimahi", "raca4g"]
    url: Annotated[str, StringConstraints(pattern=r"^https://")]
    sha256: Sha256
    license: Text
    attribution: Text
    mobility: Literal["static", "pedestrian", "car", "bus", "train", "driving"]
    member: str | None = None
    archive_sha256: Sha256 | None = None
    sample: str | None = None

    @model_validator(mode="after")
    def _consistent(self) -> Trace:
        if (self.member is None) != (self.archive_sha256 is None):
            raise ValueError(f"{self.id}: member and archive_sha256 go together")
        if self.sample is not None and self.license == UNCONFIRMED:
            raise ValueError(f"{self.id}: a trace without a confirmed licence can't have a sample")
        return self

    @property
    def filename(self) -> str:
        suffix = ".csv" if self.kind == "raca4g" else Path(self.url).suffix
        return f"{self.id}{suffix}"

    @property
    def sample_path(self) -> Path | None:
        return SAMPLE_DIR / self.sample if self.sample else None


class SyntheticTrace(_Strict):
    """A trace made by ``synthetic.generate``, in the Mahimahi format."""

    id: TraceId
    kind: Literal["mahimahi"]
    seed: int
    duration_s: Annotated[int, Field(gt=0)]
    outages: bool
    sha256: Sha256
    license: Text
    attribution: Text

    @property
    def mobility(self) -> str:
        return "synthetic"

    @property
    def filename(self) -> str:
        return f"{self.id}.down"


class Manifest(_Strict):
    traces: tuple[Trace, ...]
    synthetic: tuple[SyntheticTrace, ...]

    @model_validator(mode="after")
    def _unique_ids(self) -> Manifest:
        ids = [entry.id for entry in self.entries]
        repeated = sorted({name for name in ids if ids.count(name) > 1})
        if repeated:
            raise ValueError(f"ids used more than once: {', '.join(repeated)}")
        return self

    @property
    def entries(self) -> tuple[Trace | SyntheticTrace, ...]:
        return (*self.traces, *self.synthetic)

    def get(self, trace_id: str) -> Trace | SyntheticTrace:
        for entry in self.entries:
            if entry.id == trace_id:
                return entry
        raise KeyError(f"no trace {trace_id!r} in the manifest")


def load_manifest(path: Path | str = MANIFEST_PATH) -> Manifest:
    return Manifest.model_validate(yaml.safe_load(Path(path).read_text(encoding="utf-8")))


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()
