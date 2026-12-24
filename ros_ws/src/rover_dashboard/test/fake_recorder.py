"""A recorder that remembers what the mapper logged."""

from __future__ import annotations

import rerun as rr


class FakeRecorder:
    def __init__(self) -> None:
        self.times: list[tuple[str, object]] = []
        self.logs: list[tuple[str, object]] = []

    def set_time(self, timeline: str, *, timestamp: object) -> None:
        self.times.append((timeline, timestamp))

    def log(self, entity_path: str, entity: object) -> None:
        self.logs.append((entity_path, entity))

    def paths(self) -> list[str]:
        return [path for path, _ in self.logs]

    def path_count(self, path: str) -> int:
        return self.paths().count(path)

    def entity(self, path: str) -> object:
        for logged_path, entity in reversed(self.logs):
            if logged_path == path:
                return entity
        raise AssertionError(f"{path} was never logged: {self.paths()}")

    def scalar(self, path: str) -> float:
        entity = self.entity(path)
        assert isinstance(entity, rr.Scalars)
        return float(entity.scalars.as_arrow_array().to_pylist()[0])

    def text(self, path: str) -> str:
        entity = self.entity(path)
        assert isinstance(entity, rr.TextLog)
        return str(entity.text.as_arrow_array().to_pylist()[0])
