"""Stack control: canonical compose invocation, up/down/status (FR-1.16).

Every harness module runs Docker through :class:`Compose`, which builds the
canonical invocation from decision K13::

    docker compose --project-directory <repo> -f <repo>/docker/compose.yaml ...

so the root ``.env`` applies and relative paths resolve against the repo
root. Extra compose files are layered after the base file, in the order given,
on every call, so exec and down act on the same stack that up started.

``up`` exports ``RL_PROFILE`` and ``RL_RUN_DIR`` for the containers and waits
for ``/opt/rl/ready.sh`` on both sides; ``down`` is SIGINT-safe and always
removes the project; ``status`` prints the compose state and the impairment
qdisc of each side.

All subprocess calls go through the injected ``run(argv, env)`` callable, so
tests exercise the exact command lines with a fake runner.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from subprocess import CompletedProcess

SIDES: tuple[str, ...] = ("rover", "base")
PROFILES: tuple[str, ...] = ("baseline", "tuned", "tuned-dual")
# Overlays a profile cannot run without: tuned-dual needs both radio networks.
PROFILE_COMPOSE_FILES: dict[str, tuple[str, ...]] = {
    "tuned-dual": ("docker/compose.dual.yaml",),
}
RADIOS: tuple[str, ...] = ("radio900", "radio24")
DEFAULT_RUN_DIR = "/runs/dev"
ROUTER_WAIT_S = 30.0
CONFIG_FILES_LABEL = "com.docker.compose.project.config_files"
ROUTER_PORT_RE = re.compile(r":7447\b")

Run = Callable[[Sequence[str], dict[str, str] | None], CompletedProcess]


def run_command(cmd: Sequence[str], env: dict[str, str] | None = None) -> CompletedProcess:
    """Run a command, capturing output. Replaced by tests."""
    return subprocess.run(list(cmd), capture_output=True, text=True, env=env)


class ComposeError(Exception):
    """Raised when compose or an in-container command cannot be run."""


def one_line(text: str) -> str:
    return " ".join(text.split())


def find_repo_root(start: Path | None = None) -> Path | None:
    """Walk up from start to the directory containing docker/compose.yaml."""
    base = (start or Path.cwd()).resolve()
    for candidate in (base, *base.parents):
        if (candidate / "docker" / "compose.yaml").is_file():
            return candidate
    return None


def interfaces_by_address(ip_json: str) -> dict[str, str]:
    """Map every IPv4 address in ``ip -j addr`` output to its interface."""
    return {
        address["local"]: link["ifname"]
        for link in json.loads(ip_json)
        for address in link.get("addr_info", [])
        if address.get("family") == "inet"
    }


class Compose:
    """Runs the canonical compose invocation for one repo checkout."""

    def __init__(
        self,
        *,
        run: Run = run_command,
        repo_root: Path | str | None = None,
        env: dict[str, str] | None = None,
        start: Path | None = None,
        router_timeout_s: float = ROUTER_WAIT_S,
        compose_files: Sequence[Path | str] = (),
    ) -> None:
        self.run = run
        root = Path(repo_root) if repo_root is not None else find_repo_root(start)
        if root is None:
            raise ComposeError("no docker/compose.yaml found in this directory or its parents")
        self.repo_root = root
        self.env = dict(os.environ if env is None else env)
        self.router_timeout_s = router_timeout_s
        self.compose_files = [root / file for file in compose_files]
        for path in self.compose_files:
            if not path.is_file():
                raise ComposeError(f"compose file not found: {path}")
        # Set by up(), so one instance can run stacks on different profiles.
        self.profile_files: list[Path] = []
        # Overlays of the stack that is being removed, see down().
        self.running_files: list[Path] = []

    def files(self) -> list[Path]:
        """The compose files of this stack, base first, each of them once.

        The profile's own overlay comes before the requested ones, so those
        can build on it. If it was also requested, the requested order wins.
        """
        requested = {path.resolve() for path in self.compose_files}
        implied = [path for path in self.profile_files if path.resolve() not in requested]
        unique: dict[Path, Path] = {}
        base = self.repo_root / "docker" / "compose.yaml"
        for path in (base, *self.running_files, *implied, *self.compose_files):
            unique.setdefault(path.resolve(), path)
        return list(unique.values())

    def command(self, *args: str) -> list[str]:
        command = ["docker", "compose", "--project-directory", str(self.repo_root)]
        for path in self.files():
            command += ["-f", str(path)]
        return [*command, *args]

    def run_compose(
        self,
        *args: str,
        overrides: dict[str, str] | None = None,
    ) -> CompletedProcess:
        env = dict(self.env)
        if overrides:
            env.update(overrides)
        result = self.run(self.command(*args), env)
        if result.returncode != 0:
            reason = one_line(result.stderr) or one_line(result.stdout) or "no output"
            raise ComposeError(f"docker compose {' '.join(args)} failed: {reason}")
        return result

    def compose_output(
        self,
        *args: str,
        overrides: dict[str, str] | None = None,
    ) -> CompletedProcess:
        """Like ``run_compose`` but tolerates a non-zero exit code."""
        env = dict(self.env)
        if overrides:
            env.update(overrides)
        return self.run(self.command(*args), env)

    def exec_in(self, side: str, argv: Sequence[str]) -> CompletedProcess:
        """Run argv in one side's container; signature used by NetemBackend."""
        if side not in SIDES:
            raise ComposeError(f"unknown side: {side!r}")
        return self.run(self.command("exec", "-T", side, *argv), self.env)

    def radio_interfaces(self, side: str) -> dict[str, str]:
        """Which interface of this side is which radio, on a stack with two radios.

        Docker numbers interfaces in no fixed order, so the name says nothing.
        Each side has one host name per radio, such as ``rover-radio900``, and
        the interface that holds that address is the radio.
        """
        listing = self.exec_in(side, ["ip", "-j", "addr"])
        if listing.returncode != 0:
            raise ComposeError(f"{side}: ip addr failed: {one_line(listing.stderr)}")
        by_address = interfaces_by_address(listing.stdout)
        interfaces: dict[str, str] = {}
        for radio in RADIOS:
            name = f"{side}-{radio}"
            fields = self.exec_in(side, ["getent", "ahostsv4", name]).stdout.split()
            if not fields:
                raise ComposeError(f"{side}: no address for {name}; is this a two-radio stack?")
            if fields[0] not in by_address:
                raise ComposeError(f"{side}: no interface holds {fields[0]} ({name})")
            interfaces[radio] = by_address[fields[0]]
        return interfaces

    def _require_docker(self) -> None:
        result = self.run(["docker", "info"], self.env)
        if result.returncode != 0:
            reason = one_line(result.stderr) or one_line(result.stdout) or "no output"
            raise ComposeError(f"docker is not available: {reason}")

    def _router_listening(self, side: str) -> bool:
        result = self.exec_in(side, ["ss", "-tln"])
        return result.returncode == 0 and bool(ROUTER_PORT_RE.search(result.stdout))

    def wait_for_router(self, side: str) -> None:
        """Wait until the side's local Zenoh router listens on 7447.

        ``docker compose exec`` can reach the container before the entrypoint
        has started the router; a session created in that window fails to
        connect permanently, so readiness must not run first.
        """
        deadline = time.monotonic() + self.router_timeout_s
        while True:
            if self._router_listening(side):
                return
            if time.monotonic() >= deadline:
                raise ComposeError(
                    f"zenoh router did not listen on {side} within {self.router_timeout_s:.0f} s"
                )
            time.sleep(0.2)

    def _profile_overlays(self, profile: str) -> list[Path]:
        """The overlays a profile cannot run without; an error if one is missing."""
        if profile not in PROFILES:
            raise ComposeError(f"unknown profile: {profile!r}")
        paths = [self.repo_root / file for file in PROFILE_COMPOSE_FILES.get(profile, ())]
        for path in paths:
            if not path.is_file():
                raise ComposeError(
                    f"compose file not found: {path} (needed by profile {profile!r})"
                )
        return paths

    def up(self, *, profile: str = "tuned", run_dir: str | None = None) -> None:
        """Start both containers and wait until both sides report ready."""
        profile_files = self._profile_overlays(profile)
        run_dir = run_dir or self.env.get("RL_RUN_DIR") or DEFAULT_RUN_DIR
        self._require_docker()
        self.profile_files = profile_files
        self.run_compose(
            "up",
            "-d",
            overrides={"RL_PROFILE": profile, "RL_RUN_DIR": run_dir},
        )
        for side in SIDES:
            self.wait_for_router(side)
            ready = self.exec_in(side, ["/opt/rl/ready.sh", "--timeout", "60"])
            if ready.returncode != 0:
                reason = one_line(ready.stdout) or one_line(ready.stderr) or "no output"
                # Do not leave a half-ready stack behind.
                try:
                    self.down()
                except ComposeError:
                    pass
                raise ComposeError(f"stack not ready on {side}: {reason}")
        line = f"STACK UP: profile={profile} run_dir={run_dir}"
        if self.env.get("RL_PARAMS_OVERRIDE"):
            line += f" params_override={self.env['RL_PARAMS_OVERRIDE']}"
        print(line)

    def _recorded_overlays(self) -> list[Path]:
        """The overlays the running stack was started with, as Compose recorded them.

        Every container carries its own list. They can differ, because Compose
        keeps a container that a second ``up`` did not change.
        """
        result = self.compose_output(
            "ps", "-a", "--format", f'{{{{.Label "{CONFIG_FILES_LABEL}"}}}}'
        )
        if result.returncode != 0:
            return []
        # The first file of each stack is the base file.
        names = dict.fromkeys(
            name for line in result.stdout.splitlines() for name in line.split(",")[1:]
        )
        return [Path(name) for name in names]

    def remove_other_stack(self, profile: str) -> None:
        """Remove a running stack that has overlays this profile's does not have.

        ``compose up`` would replace its containers and leave its networks. Call
        it once before the first ``up`` of a command.
        """
        overlays = [*self._profile_overlays(profile), *self.compose_files]
        wanted = {path.resolve() for path in overlays}
        others = [p for p in self._recorded_overlays() if p.resolve() not in wanted]
        if others:
            names = ", ".join(path.name for path in others)
            print(f"Removing the running stack first; it was started with {names}")
            self.adopt_running_files()
            self.down()

    def adopt_running_files(self) -> None:
        """Layer the running stack's overlays, so that its networks go too.

        ``compose down`` removes orphaned containers but only the networks
        named in its files. An overlay that cannot be used any more is left
        out: it must not stop the rest from being removed.
        """
        self.running_files = []
        try:
            for path in self._recorded_overlays():
                if not path.is_file():
                    reason = "not found"
                else:
                    self.running_files.append(path)
                    check = self.compose_output("config", "--quiet")
                    if check.returncode == 0:
                        continue
                    self.running_files.pop()
                    reason = one_line(check.stderr) or one_line(check.stdout) or "no output"
                print(
                    f"WARNING: {path} ignored, its networks may be left behind: {reason}",
                    file=sys.stderr,
                )
        except KeyboardInterrupt:
            pass

    def down(self) -> None:
        """Stop the stack and remove the project, even after an interrupt."""
        stop_error: str | None = None
        try:
            self.run_compose("stop", "-t", "15")
        except KeyboardInterrupt:
            pass
        except ComposeError as exc:
            stop_error = str(exc)
        try:
            self.run_compose("down", "-v", "--remove-orphans")
        except KeyboardInterrupt:
            # A second interrupt while removing: run compose down once more,
            # non-interactively, and report whatever happens.
            self.run_compose("down", "-v", "--remove-orphans")
        if stop_error is not None:
            print(
                f"WARNING: compose stop failed, project removed anyway: {stop_error}",
                file=sys.stderr,
            )
        self.running_files = []
        print("STACK DOWN")

    def status(self) -> int:
        """Print the compose state and each side's netem qdisc."""
        self._require_docker()
        ps = self.compose_output("ps", "--format", "{{.Service}} {{.State}}")
        if ps.returncode != 0:
            reason = one_line(ps.stderr) or one_line(ps.stdout) or "no output"
            raise ComposeError(f"docker compose ps failed: {reason}")
        lines = [line for line in ps.stdout.splitlines() if line.strip()]
        print(f"STACK STATUS: {'running' if lines else 'stopped'}")
        for line in lines:
            print(f"  {line}")
        if lines:
            for side in SIDES:
                result = self.exec_in(side, ["tc", "qdisc", "show"])
                if result.returncode != 0:
                    reason = one_line(result.stderr) or one_line(result.stdout) or "no output"
                    print(f"{side} qdisc: unavailable: {reason}")
                    continue
                netem = [line.strip() for line in result.stdout.splitlines() if "netem" in line]
                if netem:
                    for line in netem:
                        print(f"{side} qdisc: {line}")
                else:
                    print(f"{side} qdisc: none")
        return 0


def main(
    *,
    action: str,
    run: Run = run_command,
    repo_root: Path | str | None = None,
    env: dict[str, str] | None = None,
    start: Path | None = None,
    compose_files: Sequence[Path | str] = (),
    **options: object,
) -> int:
    compose = Compose(
        run=run, repo_root=repo_root, env=env, start=start, compose_files=compose_files
    )
    if action == "up":
        profile = str(options.get("profile", "tuned"))
        compose.remove_other_stack(profile)
        compose.up(
            profile=profile,
            run_dir=str(options["run_dir"]) if options.get("run_dir") else None,
        )
        return 0
    if action == "down":
        compose.adopt_running_files()
        compose.down()
        return 0
    if action == "status":
        return compose.status()
    raise ComposeError(f"unknown compose action: {action!r}")
