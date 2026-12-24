"""Stack-control tests: canonical invocation, up/down/status with a fake runner."""

from __future__ import annotations

import json
import subprocess
from collections.abc import Sequence
from pathlib import Path

import pytest
import yaml
from rover_link_harness import compose as compose_module
from rover_link_harness.compose import Compose, ComposeError


def _completed(argv, returncode=0, stdout="", stderr=""):
    return subprocess.CompletedProcess(list(argv), returncode, stdout=stdout, stderr=stderr)


def _compose_args(commands: list[str]) -> list[str]:
    """The compose subcommand and its arguments, after any number of -f files."""
    index = 4
    while commands[index : index + 1] == ["-f"]:
        index += 2
    return commands[index:]


def _compose_files(commands: list[str]) -> list[str]:
    end = len(commands) - len(_compose_args(commands))
    return commands[5:end:2]


class FakeRunner:
    def __init__(
        self,
        *,
        docker_ok: bool = True,
        ready_ok: dict[str, bool] | None = None,
        ps_output: str = "",
        qdisc: dict[str, str] | None = None,
        stop_interrupt: bool = False,
        stop_ok: bool = True,
        down_ok: bool = True,
        router_listening: bool = True,
        running_files: list[Path] | None = None,
        broken_files: Sequence[Path] = (),
        running_labels: list[list[Path]] | None = None,
    ) -> None:
        self.calls: list[tuple[list[str], dict[str, str] | None]] = []
        self.docker_ok = docker_ok
        self.ready_ok = ready_ok or {"rover": True, "base": True}
        self.ps_output = ps_output
        self.qdisc = qdisc or {}
        self.stop_interrupt = stop_interrupt
        self.stop_ok = stop_ok
        self.down_ok = down_ok
        self.router_listening = router_listening
        self.running_files = running_files or []
        self.broken_files = {str(path) for path in broken_files}
        # One list of files per container.
        self.running_labels = running_labels or [self.running_files] * 2

    def __call__(self, cmd, env=None):
        commands = list(cmd)
        self.calls.append((commands, dict(env) if env is not None else None))
        if commands[:2] == ["docker", "info"]:
            if self.docker_ok:
                return _completed(commands)
            return _completed(commands, returncode=1, stderr="Cannot connect to the Docker daemon")
        assert commands[:3] == ["docker", "compose", "--project-directory"], commands
        args = _compose_args(commands)
        if args[:2] == ["up", "-d"]:
            return _completed(commands, returncode=0)
        if args[:3] == ["exec", "-T", "rover"] or args[:3] == ["exec", "-T", "base"]:
            side = args[2]
            inner = args[3:]
            if inner[:2] == ["ss", "-tln"]:
                listening = (
                    "LISTEN 0 4096 127.0.0.1:7447 0.0.0.0:*\n" if self.router_listening else ""
                )
                return _completed(commands, stdout=listening)
            if inner[:1] == ["/opt/rl/ready.sh"]:
                if self.ready_ok.get(side, True):
                    return _completed(commands, stdout="READY: 9/9 topics\n")
                return _completed(commands, returncode=1, stdout="NOT READY: missing: /rl/x\n")
            if inner[:2] == ["tc", "qdisc"]:
                return _completed(commands, stdout=self.qdisc.get(side, ""))
            return _completed(commands)
        if args[:3] == ["stop", "-t", "15"]:
            if self.stop_interrupt:
                raise KeyboardInterrupt
            if self.stop_ok:
                return _completed(commands)
            return _completed(commands, returncode=1, stderr="stop failed")
        if args[:2] == ["down", "-v"]:
            if not self.down_ok:
                return _completed(commands, returncode=1, stderr="down failed")
            return _completed(commands)
        if args[:2] == ["ps", "--format"]:
            return _completed(commands, stdout=self.ps_output)
        if args == ["ps", "-a", "--format", '{{.Label "com.docker.compose.project.config_files"}}']:
            labels = [",".join(str(path) for path in files) for files in self.running_labels]
            return _completed(commands, stdout="".join(f"{label}\n" for label in labels if label))
        if args == ["config", "--quiet"]:
            if not self.broken_files & set(_compose_files(commands)):
                return _completed(commands)
            return _completed(commands, returncode=1, stderr="required variable is missing")
        raise AssertionError(f"unexpected command: {commands}")

    def compose_args(self, index: int = -1) -> list[str]:
        return _compose_args(self.calls[index][0])

    def subcommands(self) -> list[list[str]]:
        return [_compose_args(commands) for commands in self.compose_calls()]

    def compose_calls(self) -> list[list[str]]:
        return [commands for commands, _ in self.calls if commands[:2] == ["docker", "compose"]]


@pytest.fixture
def repo_root(tmp_path: Path) -> Path:
    (tmp_path / "docker").mkdir()
    (tmp_path / "docker" / "compose.yaml").write_text("services: {}\n", encoding="utf-8")
    return tmp_path


def test_canonical_invocation(repo_root, tmp_path):
    runner = FakeRunner()
    compose = Compose(run=runner, repo_root=repo_root, env={"COMPOSE_PROJECT_NAME": "rl-test"})
    compose.run_compose("up", "-d")
    commands, env = runner.calls[0]
    assert commands == [
        "docker",
        "compose",
        "--project-directory",
        str(repo_root),
        "-f",
        str(repo_root / "docker" / "compose.yaml"),
        "up",
        "-d",
    ]
    assert env["COMPOSE_PROJECT_NAME"] == "rl-test"


def test_exec_in_uses_t_flag(repo_root):
    runner = FakeRunner()
    compose = Compose(run=runner, repo_root=repo_root)
    compose.exec_in("rover", ["getent", "hosts", "base"])
    assert runner.compose_args() == ["exec", "-T", "rover", "getent", "hosts", "base"]


def test_up_exports_profile_and_run_dir(repo_root, capsys):
    runner = FakeRunner()
    compose = Compose(run=runner, repo_root=repo_root)
    compose.up(profile="tuned", run_dir="/runs/cellx")
    up_env = runner.calls[1][1]
    assert up_env["RL_PROFILE"] == "tuned"
    assert up_env["RL_RUN_DIR"] == "/runs/cellx"
    execs = runner.subcommands()
    assert ["exec", "-T", "rover", "/opt/rl/ready.sh", "--timeout", "60"] in execs
    assert ["exec", "-T", "base", "/opt/rl/ready.sh", "--timeout", "60"] in execs
    assert capsys.readouterr().out == "STACK UP: profile=tuned run_dir=/runs/cellx\n"


def test_up_defaults_run_dir(repo_root):
    runner = FakeRunner()
    Compose(run=runner, repo_root=repo_root).up()
    up_env = runner.calls[1][1]
    assert up_env["RL_RUN_DIR"] == "/runs/dev"


def test_up_rejects_unknown_profile(repo_root):
    compose = Compose(run=FakeRunner(), repo_root=repo_root)
    with pytest.raises(ComposeError):
        compose.up(profile="fast")


def test_up_ready_failure_downs_the_stack(repo_root):
    runner = FakeRunner(ready_ok={"rover": True, "base": False})
    compose = Compose(run=runner, repo_root=repo_root)
    with pytest.raises(ComposeError) as excinfo:
        compose.up(profile="baseline")
    assert "stack not ready on base" in str(excinfo.value)
    assert ["stop", "-t", "15"] in runner.subcommands()
    assert ["down", "-v", "--remove-orphans"] in runner.subcommands()


def test_up_requires_docker(repo_root):
    compose = Compose(run=FakeRunner(docker_ok=False), repo_root=repo_root)
    with pytest.raises(ComposeError) as excinfo:
        compose.up()
    assert "docker is not available" in str(excinfo.value)


def test_down_is_sigint_safe(repo_root, capsys):
    runner = FakeRunner(stop_interrupt=True)
    compose = Compose(run=runner, repo_root=repo_root)
    compose.down()
    order = [args[0] for args in runner.subcommands()]
    assert order == ["stop", "down"]
    assert capsys.readouterr().out == "STACK DOWN\n"


def test_down_still_removes_after_stop_error(repo_root, capsys):
    runner = FakeRunner(stop_ok=False)
    compose = Compose(run=runner, repo_root=repo_root)
    compose.down()
    captured = capsys.readouterr()
    assert captured.out == "STACK DOWN\n"
    assert "compose stop failed" in captured.err
    assert ["down", "-v", "--remove-orphans"] in runner.subcommands()


def test_status_shows_qdisc_both_sides(repo_root, capsys):
    netem = "qdisc netem 8001: root refcnt 2 limit 20 delay 100.0ms loss 1%"
    runner = FakeRunner(
        ps_output="rover running\nbase running\n",
        qdisc={"rover": f"{netem}\n", "base": f"{netem}\n"},
    )
    code = Compose(run=runner, repo_root=repo_root).status()
    out = capsys.readouterr().out
    assert code == 0
    assert "STACK STATUS: running" in out
    assert f"rover qdisc: {netem}" in out
    assert f"base qdisc: {netem}" in out


def test_status_stopped_skips_exec(repo_root, capsys):
    runner = FakeRunner(ps_output="")
    code = Compose(run=runner, repo_root=repo_root).status()
    out = capsys.readouterr().out
    assert code == 0
    assert out == "STACK STATUS: stopped\n"
    assert all(args[0] != "exec" for args in runner.subcommands())


def test_status_reports_no_qdisc(repo_root, capsys):
    runner = FakeRunner(
        ps_output="rover running\nbase running\n",
        qdisc={"rover": "qdisc noqueue 0: dev lo root refcnt 2\n", "base": ""},
    )
    Compose(run=runner, repo_root=repo_root).status()
    out = capsys.readouterr().out
    assert "rover qdisc: none" in out
    assert "base qdisc: none" in out


def test_missing_repo_root(tmp_path):
    empty = tmp_path / "empty"
    empty.mkdir()
    with pytest.raises(ComposeError) as excinfo:
        Compose(run=FakeRunner(), repo_root=None, start=empty)
    assert "no docker/compose.yaml" in str(excinfo.value)


def test_main_dispatch(repo_root, capsys):
    runner = FakeRunner(ps_output="")
    assert compose_module.main(action="up", run=runner, repo_root=repo_root) == 0
    assert compose_module.main(action="down", run=runner, repo_root=repo_root) == 0
    assert compose_module.main(action="status", run=runner, repo_root=repo_root) == 0
    with pytest.raises(ComposeError):
        compose_module.main(action="sideways", run=runner, repo_root=repo_root)


def test_up_waits_for_router_before_readiness(repo_root):
    runner = FakeRunner()
    Compose(run=runner, repo_root=repo_root).up(profile="tuned")
    order = [args[0] for args in runner.subcommands()]
    assert order[:3] == ["up", "exec", "exec"]
    subcommands = runner.subcommands()
    assert subcommands[1] == ["exec", "-T", "rover", "ss", "-tln"]
    assert subcommands[2] == ["exec", "-T", "rover", "/opt/rl/ready.sh", "--timeout", "60"]


def test_up_fails_when_router_never_listens(repo_root):
    runner = FakeRunner(router_listening=False)
    compose = Compose(run=runner, repo_root=repo_root, router_timeout_s=0.01)
    with pytest.raises(ComposeError) as excinfo:
        compose.up(profile="tuned")
    assert "zenoh router did not listen on rover" in str(excinfo.value)


def _overlay(repo_root: Path, name: str) -> Path:
    path = repo_root / "docker" / name
    path.write_text("services: {}\n", encoding="utf-8")
    return path


def test_overlays_follow_the_base_file_in_order_for_every_call(repo_root):
    second = _overlay(repo_root, "b.yaml")
    first = _overlay(repo_root, "z.yaml")
    runner = FakeRunner(ps_output="rover running\nbase running\n")
    compose = Compose(run=runner, repo_root=repo_root, compose_files=["docker/z.yaml", str(second)])
    compose.up()
    compose.status()
    compose.down()
    assert {args[0] for args in runner.subcommands()} == {"up", "exec", "ps", "stop", "down"}
    base = repo_root / "docker" / "compose.yaml"
    for commands in runner.compose_calls():
        assert _compose_files(commands) == [str(base), str(first), str(second)]


def test_relative_overlay_ignores_the_working_directory(repo_root, tmp_path_factory, monkeypatch):
    overlay = _overlay(repo_root, "nav.yaml")
    monkeypatch.chdir(tmp_path_factory.mktemp("elsewhere"))
    compose = Compose(run=FakeRunner(), repo_root=repo_root, compose_files=["docker/nav.yaml"])
    assert _compose_files(compose.command("ps"))[1:] == [str(overlay)]


def test_a_file_is_layered_once(repo_root):
    overlay = _overlay(repo_root, "nav.yaml")
    compose = Compose(
        run=FakeRunner(),
        repo_root=repo_root,
        compose_files=["docker/compose.yaml", "docker/nav.yaml", "docker/../docker/nav.yaml"],
    )
    assert _compose_files(compose.command("ps"))[1:] == [str(overlay)]


def test_missing_overlay_fails_before_any_command(repo_root):
    runner = FakeRunner()
    with pytest.raises(ComposeError) as excinfo:
        Compose(run=runner, repo_root=repo_root, compose_files=["docker/nope.yaml"])
    assert str(excinfo.value) == f"compose file not found: {repo_root / 'docker' / 'nope.yaml'}"
    assert runner.calls == []


def test_main_passes_compose_files(repo_root):
    overlay = _overlay(repo_root, "nav.yaml")
    runner = FakeRunner()
    compose_module.main(
        action="up", run=runner, repo_root=repo_root, compose_files=["docker/nav.yaml"]
    )
    assert all(_compose_files(c)[1:] == [str(overlay)] for c in runner.compose_calls())


def test_dual_profile_layers_the_dual_overlay(repo_root):
    dual = _overlay(repo_root, "compose.dual.yaml")
    runner = FakeRunner()
    compose = Compose(run=runner, repo_root=repo_root)
    compose.up(profile="tuned-dual")
    compose.down()
    assert runner.calls[1][1]["RL_PROFILE"] == "tuned-dual"
    assert all(_compose_files(c)[1:] == [str(dual)] for c in runner.compose_calls())


def test_dual_overlay_comes_before_the_files_that_build_on_it(repo_root):
    dual = _overlay(repo_root, "compose.dual.yaml")
    nav = _overlay(repo_root, "nav.yaml")
    runner = FakeRunner()
    compose = Compose(run=runner, repo_root=repo_root, compose_files=["docker/nav.yaml"])
    compose.up(profile="tuned-dual")
    assert _compose_files(runner.compose_calls()[0])[1:] == [str(dual), str(nav)]


def test_explicit_dual_overlay_is_layered_once_where_it_was_given(repo_root):
    dual = _overlay(repo_root, "compose.dual.yaml")
    nav = _overlay(repo_root, "nav.yaml")
    runner = FakeRunner()
    compose = Compose(
        run=runner,
        repo_root=repo_root,
        compose_files=["docker/nav.yaml", "docker/compose.dual.yaml"],
    )
    compose.up(profile="tuned-dual")
    assert _compose_files(runner.compose_calls()[0])[1:] == [str(nav), str(dual)]


def test_dual_overlay_ends_with_the_dual_profile(repo_root):
    """A sweep reuses one Compose for cells on different profiles."""
    _overlay(repo_root, "compose.dual.yaml")
    runner = FakeRunner()
    compose = Compose(run=runner, repo_root=repo_root)
    compose.up(profile="tuned-dual")
    compose.down()
    runner.calls.clear()
    compose.up(profile="tuned")
    compose.down()
    assert all(_compose_files(c)[1:] == [] for c in runner.compose_calls())


def test_dual_profile_without_its_overlay_fails_before_any_command(repo_root):
    runner = FakeRunner()
    with pytest.raises(ComposeError) as excinfo:
        Compose(run=runner, repo_root=repo_root).up(profile="tuned-dual")
    missing = repo_root / "docker" / "compose.dual.yaml"
    assert str(excinfo.value) == (
        f"compose file not found: {missing} (needed by profile 'tuned-dual')"
    )
    assert runner.calls == []


def _removal_files(runner: FakeRunner) -> list[list[str]]:
    calls = [c for c in runner.compose_calls() if _compose_args(c)[0] in ("stop", "down")]
    assert len(calls) == 2
    return [_compose_files(c)[1:] for c in calls]


def test_down_removes_a_stack_with_the_files_it_was_started_with(repo_root):
    """`compose down` only removes networks named in the files it is given."""
    dual = _overlay(repo_root, "compose.dual.yaml")
    nav = _overlay(repo_root, "nav.yaml")
    base = repo_root / "docker" / "compose.yaml"
    runner = FakeRunner(running_files=[base, dual, nav])
    assert compose_module.main(action="down", run=runner, repo_root=repo_root) == 0
    assert _removal_files(runner) == [[str(dual), str(nav)]] * 2


def test_down_without_overlays_uses_the_base_file_only(repo_root, capsys):
    base = repo_root / "docker" / "compose.yaml"
    runner = FakeRunner(running_files=[base])
    assert compose_module.main(action="down", run=runner, repo_root=repo_root) == 0
    assert _removal_files(runner) == [[], []]
    assert capsys.readouterr().err == ""


@pytest.mark.parametrize("why", ["gone", "broken"])
def test_down_leaves_out_only_the_overlay_it_cannot_use(repo_root, capsys, why):
    dual = _overlay(repo_root, "compose.dual.yaml")
    nav = _overlay(repo_root, "nav.yaml")
    bad = repo_root / "docker" / "bad.yaml" if why == "gone" else _overlay(repo_root, "bad.yaml")
    base = repo_root / "docker" / "compose.yaml"
    runner = FakeRunner(
        running_files=[base, dual, bad, nav], broken_files=[bad] if why == "broken" else []
    )
    assert compose_module.main(action="down", run=runner, repo_root=repo_root) == 0
    assert _removal_files(runner) == [[str(dual), str(nav)]] * 2
    err = capsys.readouterr().err
    assert err.count("networks may be left behind") == 1
    assert f"{bad} ignored" in err


def test_down_reads_the_files_of_every_container(repo_root):
    """A container that a second `up` did not change keeps its first list."""
    dual = _overlay(repo_root, "compose.dual.yaml")
    nav = _overlay(repo_root, "nav.yaml")
    base = repo_root / "docker" / "compose.yaml"
    runner = FakeRunner(running_labels=[[base], [base, dual], [base, dual, nav]])
    assert compose_module.main(action="down", run=runner, repo_root=repo_root) == 0
    assert _removal_files(runner) == [[str(dual), str(nav)]] * 2


def test_up_first_removes_a_stack_with_other_overlays(repo_root, capsys):
    dual = _overlay(repo_root, "compose.dual.yaml")
    base = repo_root / "docker" / "compose.yaml"
    runner = FakeRunner(running_files=[base, dual])
    assert compose_module.main(action="up", run=runner, repo_root=repo_root, profile="tuned") == 0
    steps = [args[0] for args in runner.subcommands() if args[0] in ("stop", "down", "up")]
    assert steps == ["stop", "down", "up"]
    assert _removal_files(runner) == [[str(dual)]] * 2
    (up,) = [c for c in runner.compose_calls() if _compose_args(c)[0] == "up"]
    assert _compose_files(up) == [str(base)]
    assert "it was started with compose.dual.yaml" in capsys.readouterr().out


@pytest.mark.parametrize("profile", ["tuned", "tuned-dual"])
def test_up_keeps_a_stack_with_the_same_or_fewer_overlays(repo_root, profile):
    dual = _overlay(repo_root, "compose.dual.yaml")
    base = repo_root / "docker" / "compose.yaml"
    runner = FakeRunner(running_files=[base, dual] if profile == "tuned-dual" else [base])
    assert compose_module.main(action="up", run=runner, repo_root=repo_root, profile=profile) == 0
    assert "down" not in {args[0] for args in runner.subcommands()}


def test_a_profile_that_cannot_start_leaves_the_running_stack_alone(repo_root):
    other = _overlay(repo_root, "nav.yaml")
    base = repo_root / "docker" / "compose.yaml"
    runner = FakeRunner(running_files=[base, other])
    with pytest.raises(ComposeError, match="compose.dual.yaml"):
        compose_module.main(action="up", run=runner, repo_root=repo_root, profile="tuned-dual")
    assert runner.calls == []


def test_up_names_the_settings_of_this_run(repo_root, capsys):
    env = {"RL_PARAMS_OVERRIDE": "/runs/key7/params_override.yaml"}
    Compose(run=FakeRunner(), repo_root=repo_root, env=env).up(run_dir="/runs/key7")
    assert capsys.readouterr().out == (
        "STACK UP: profile=tuned run_dir=/runs/key7 "
        "params_override=/runs/key7/params_override.yaml\n"
    )


def test_status_needs_no_overlay(repo_root, capsys):
    """ps and exec find containers by project and service, not by file."""
    runner = FakeRunner(ps_output="rover running\nbase running\nplayer running\n")
    assert compose_module.main(action="status", run=runner, repo_root=repo_root) == 0
    assert "player running" in capsys.readouterr().out
    assert all(_compose_files(c)[1:] == [] for c in runner.compose_calls())


def test_every_mounted_folder_is_in_a_fresh_checkout():
    # Docker creates a missing mount source as root. On Linux the harness, which
    # runs as a normal user, can then not write into it.
    root = Path(__file__).resolve().parents[2]
    services = yaml.safe_load((root / "docker" / "compose.yaml").read_text())["services"]
    sources = {
        volume.split(":")[0]
        for service in services.values()
        for volume in service.get("volumes", [])
        if volume.startswith("./")
    }
    assert "./runs" in sources

    for source in sorted(sources):
        tracked = subprocess.run(
            ["git", "ls-files", "--", source], cwd=root, capture_output=True, text=True, check=True
        )
        assert tracked.stdout.strip(), f"{source} is not in the repository"


# `ip -j addr` (only the names and addresses) and `getent ahostsv4`, recorded on
# both sides of a running two-radio stack.
RECORDED = {
    "rover": {
        "ip_addr": [
            {
                "ifname": "lo",
                "addr_info": [
                    {"family": "inet", "local": "127.0.0.1"},
                    {"family": "inet6", "local": "::1"},
                ],
            },
            {"ifname": "eth0", "addr_info": [{"family": "inet", "local": "172.19.0.2"}]},
            {"ifname": "eth1", "addr_info": [{"family": "inet", "local": "172.20.0.2"}]},
        ],
        "getent": {
            "rover-radio900": (
                "172.20.0.2      STREAM rover-radio900\n"
                "172.20.0.2      DGRAM  \n"
                "172.20.0.2      RAW    \n"
            ),
            "rover-radio24": (
                "172.19.0.2      STREAM rover-radio24\n"
                "172.19.0.2      DGRAM  \n"
                "172.19.0.2      RAW    \n"
            ),
        },
    },
    "base": {
        "ip_addr": [
            {
                "ifname": "lo",
                "addr_info": [
                    {"family": "inet", "local": "127.0.0.1"},
                    {"family": "inet6", "local": "::1"},
                ],
            },
            {"ifname": "eth0", "addr_info": [{"family": "inet", "local": "172.19.0.3"}]},
            {"ifname": "eth1", "addr_info": [{"family": "inet", "local": "172.20.0.3"}]},
            {"ifname": "eth2", "addr_info": [{"family": "inet", "local": "172.18.0.2"}]},
        ],
        "getent": {
            "base-radio900": (
                "172.20.0.3      STREAM base-radio900\n"
                "172.20.0.3      DGRAM  \n"
                "172.20.0.3      RAW    \n"
            ),
            "base-radio24": (
                "172.19.0.3      STREAM base-radio24\n"
                "172.19.0.3      DGRAM  \n"
                "172.19.0.3      RAW    \n"
            ),
        },
    },
}


def _recorded_side(command: list[str]) -> subprocess.CompletedProcess:
    side, *inner = _compose_args(command)[2:]
    if inner == ["ip", "-j", "addr"]:
        return _completed(command, stdout=json.dumps(RECORDED[side]["ip_addr"]))
    assert inner[:2] == ["getent", "ahostsv4"], inner
    found = RECORDED[side]["getent"].get(inner[2])
    return _completed(command, stdout=found or "", returncode=0 if found else 2)


def test_radio_interfaces_of_a_recorded_stack(repo_root):
    stack = Compose(repo_root=repo_root, run=lambda command, env=None: _recorded_side(command))
    # Not in the order of the names: Docker numbers the interfaces.
    assert stack.radio_interfaces("rover") == {"radio900": "eth1", "radio24": "eth0"}
    assert stack.radio_interfaces("base") == {"radio900": "eth1", "radio24": "eth0"}


def test_radio_interfaces_needs_a_two_radio_stack(repo_root):
    def one_radio(command, env=None):
        if "getent" in command:
            return _completed(command, returncode=2)
        return _recorded_side(command)

    stack = Compose(repo_root=repo_root, run=one_radio)
    with pytest.raises(ComposeError, match="no address for rover-radio900"):
        stack.radio_interfaces("rover")


def test_radio_interfaces_never_guesses(repo_root):
    def moved(command, env=None):
        if "getent" in command:
            return _completed(command, stdout="172.31.0.9      STREAM rover-radio900\n")
        return _recorded_side(command)

    stack = Compose(repo_root=repo_root, run=moved)
    with pytest.raises(ComposeError, match="no interface holds 172.31.0.9"):
        stack.radio_interfaces("rover")
