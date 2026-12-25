"""``scripts/quiet-session.sh`` against fake commands and a tiny repository.

Only bash, git, the script and its list checker are real. The fakes keep their
state in ``$FAKE``: ``loads`` (what ``uptime`` answers, one line per call, the
last one repeats), ``stacks/<compose project>``, ``calls`` and a few switches.
"""

from __future__ import annotations

import contextlib
import importlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from collections.abc import Iterator
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "quiet-session.sh"
# Only ends a test that hangs. How fast the script is on a busy machine is not tested.
HANG_S = 180
# In a block: change the load whole. While a file is written in place it is empty for a
# moment, and a sample taken then finds the next number of the line, 9.00.
SET_LOAD = 'echo {} > "$FAKE/next" && mv -f "$FAKE/next" "$FAKE/loads"'
# In a fake: say that it is running and wait until the test lets it go on.
HOLD = 'touch "$FAKE/holding"; until [ -e "$FAKE/go" ]; do sleep 0.02; done'

UPTIME = r"""
{ read -r load; IFS= read -r -d '' rest; } < "$FAKE/loads"
# Whole or not at all: the watcher is killed at any moment, also in the middle of this.
new="$FAKE/loads.$$"
[ -z "$rest" ] || { printf '%s' "$rest" > "$new" && mv -f "$new" "$FAKE/loads"; }
if [ -e "$FAKE/linux" ]; then
  echo " 10:00:00 up 1 day,  2 users,  load average: $load, 9.00, 9.00"
else
  echo "10:00  up 1 day, 2 users, load averages: $load 9.00 9.00"
fi
"""

DOCKER = r"""
echo "docker $*" >> "$FAKE/calls"
case "$*" in
  *" down "*)
    if [ -e "$FAKE/slow-down" ]; then @HOLD@; fi
    [ ! -e "$FAKE/fail-down" ] || exit 1 ;;
esac
project=${4##*=}
case "$*" in
  "info --format"*) echo "29.6.1 10 16747835392" ;;
  "image inspect"*Id*) [ ! -e "$FAKE/image" ] || echo "$(<"$FAKE/image")" ;;
  "image inspect"*Architecture*) echo "$(<"$FAKE/architecture")" ;;
  "compose -p "*" down "*) [ ! -e "$FAKE/stacks/$3" ] || rm "$FAKE/stacks/$3" ;;
  "ps -aq --filter label="*) [ ! -e "$FAKE/stacks/$project" ] || echo "$project" ;;
esac
[ "$1" != image ] || [ -e "$FAKE/image" ]
""".replace("@HOLD@", HOLD)

MAKE = r"""
echo "make $*" >> "$FAKE/calls"
[ "$1" != image ] || echo sha256:built > "$FAKE/image"
"""

UV = r"""
echo "uv $*" >> "$FAKE/calls"
if [ "$1" = sync ]; then
  mkdir -p .venv/bin
  ln -sf "${0%/*}/rover-link" .venv/bin/rover-link
  exit
fi
shift
while [ "${1#--}" != "$1" ]; do shift; done
if [ "$1" = python ]; then
  [ -d "$FAKE/plan" ] || { shift; exec "$REAL_PYTHON" "$@"; }
  cp -R "$FAKE/plan/." "$5"  # python <checker> <list> --write <folder>
  exit
fi
exec "$@"
"""

# Measures one cell per condition and repetition, each with the kinds of files
# a real one leaves behind.
ROVER_LINK = r"""
echo "rover-link $*" >> "$FAKE/calls"
command=$1; shift
case "$command" in
sweep)
  matrix=$1 out=$3 reps=$5 failed=0 done=0 n=0
  name=$(basename "$matrix" .yaml)
  env | grep '^RL_' | sort > "$FAKE/env-$name"
  total=$(( $(grep -c 'id:' "$matrix") * reps ))
  while [ $n -lt $total ]; do
    n=$((n + 1)) cell="$out/c$n/tuned/rep01"
    if [ -e "$cell/done.marker" ]; then
      echo "SKIP (done): c$n"; done=$((done + 1)); continue
    fi
    : > "$FAKE/stacks/$COMPOSE_PROJECT_NAME"
    if [ -e "$FAKE/hold-$name-$n" ]; then
      touch "$FAKE/holding"
      trap 'echo INTERRUPTED; exit 130' INT
      while :; do sleep 0.05; done
    fi
    echo "measured $name $n" >> "$FAKE/calls"
    if [ -e "$FAKE/fail-$name-$n" ]; then
      echo "ERROR: cell c$n failed: no router" >&2; failed=1; continue
    fi
    mkdir -p "$cell/bag_rover"
    echo '{}' > "$cell/condition.json"
    : > "$cell/teleop_rx.jsonl" > "$cell/bag_rover/bag_rover_0.mcap" > "$cell/x.rrd"
    : > "$cell/done.marker"
    echo "DONE: c$n"; done=$((done + 1))
  done
  echo "SWEEP COMPLETE: $done/$total cells"
  exit $failed ;;
analyze)
  [ ! -e "$FAKE/fail-analysis" ] || exit 1
  echo "condition_id,contended,note" > "$1/summary.csv"
  for marker in "$1"/*/*/rep*/done.marker; do
    echo "c,$(cat "$FAKE/contended" 2>/dev/null || echo False),x" >> "$1/summary.csv"
  done
  echo '{}' > "$1/meta.json"; echo '# report' > "$1/report.md"
  mkdir -p "$1/plots"; touch "$1/plots/a.png" ;;
gate)
  cat "$FAKE/gates"
  grep -q '^GATES' "$FAKE/gates" && ! grep -q '^FAIL' "$FAKE/gates" ;;
esac
"""

FAKES = {
    "uptime": UPTIME,
    "docker": DOCKER,
    "make": MAKE,
    "uv": UV,
    "rover-link": ROVER_LINK,
    # Only the number matters: free kilobytes in the fourth column of the second line.
    "df": 'echo "Filesystem 1024-blocks Used Available"; echo "/dev/x 9 9 $(<"$FAKE/free")"\n',
    "caffeinate": 'echo "caffeinate $*" >> "$FAKE/calls"\n',
}

MATRIX = """\
duration_s: 30
conditions:
  - {id: a, delay_ms: 100}
  - {id: b, delay_ms: 100}
profiles: [tuned]
"""

GATES = """\
gates:
  - id: G1
    checks: [{condition: a, profile: tuned, column: teleop_p95_ms, op: "<=", value: 400}]
"""


def install_fakes(tmp_path: Path, fakes: dict[str, str]) -> dict[str, str]:
    """Write the fakes and return an environment in which they come first."""
    fake = tmp_path / "fake"
    (fake / "stacks").mkdir(parents=True)
    (fake / "calls").touch()
    (fake / "loads").write_text("1.50\n")
    (fake / "free").write_text("50000000")
    (fake / "gates").write_text("PASS G1 fine\nGATES: 1/1 PASSED\n")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for name, body in fakes.items():
        (bin_dir / name).write_text(f"#!/bin/bash\n{body}")
        (bin_dir / name).chmod(0o755)
    git_dir = Path(shutil.which("git") or "/usr/bin/git").parent
    return {
        "PATH": f"{bin_dir}:/usr/bin:/bin:{git_dir}",
        "HOME": str(tmp_path / "home"),
        "FAKE": str(fake),
        "REAL_PYTHON": sys.executable,
        "PYTHONDONTWRITEBYTECODE": "1",
        "GIT_CONFIG_GLOBAL": "/dev/null",
        "RLS_POLL_S": "0.02",
        "RLS_SAMPLE_S": "0.2",
        "RLS_STOP_S": "5",
    }


def make_repo(path: Path, files: dict[str, str]) -> Path:
    for name, text in files.items():
        (path / name).parent.mkdir(parents=True, exist_ok=True)
        (path / name).write_text(text)
    git = ["git", "-C", str(path), "-c", "user.name=t", "-c", "user.email=t@example.com"]
    subprocess.run([*git[:3], "init", "-q", "-b", "main"], check=True)
    subprocess.run([*git, "add", "-A"], check=True)
    subprocess.run([*git, "-c", "commit.gpgsign=false", "commit", "-q", "-m", "x"], check=True)
    return path


@pytest.fixture(scope="module")
def repo(tmp_path_factory) -> Path:
    files = {f"configs/sweeps/{name}.yaml": MATRIX for name in ("one", "two", "three")}
    files["configs/sweeps/broken.yaml"] = MATRIX.replace("duration_s", "duration")
    files["configs/gates/gates.yaml"] = GATES
    files["configs/gates/broken.yaml"] = GATES.replace("teleop_p95_ms", "teleop_p95")
    files["configs/gates/misspelt.yaml"] = GATES.replace("condition: a", "scop: x, condition: a")
    files["configs/gates/other.yaml"] = GATES.replace("condition: a", "condition: z") + (
        '  - {id: G2, bypass: {failsafe_ms: {op: "<=", value: 600}}}\n'
    )
    files["docker/compose.yaml"] = "services: {}\n"
    files["docker/more.yaml"] = "services: {}\n"
    files[".gitignore"] = "runs/\n"
    return make_repo(tmp_path_factory.mktemp("repo"), files)


def sweep_block(name: str, **extra: object) -> dict:
    return {"name": name, "sweep": f"configs/sweeps/{name}.yaml", "reps": 1, **extra}


class Session:
    def __init__(self, tmp_path: Path, repo: Path, checker) -> None:
        self.checker = checker
        self.tmp = tmp_path
        self.env = install_fakes(tmp_path, FAKES) | {"RLS_REPO": str(repo)}
        self.fake = tmp_path / "fake"
        self.out = tmp_path / "out"
        self.work = tmp_path / "work"
        self.list = tmp_path / "list.yaml"
        self.started: list[subprocess.Popen] = []

    def blocks(self, *blocks: dict) -> None:
        self.list.write_text(json.dumps({"blocks": blocks}))  # JSON is YAML

    def planned(self, *blocks: dict) -> None:
        """Like blocks(), but checks the list here: a Python less for every session."""
        self.blocks(*blocks)
        with contextlib.chdir(self.env["RLS_REPO"]):
            assert self.checker.main([str(self.list), "--write", str(self.fake / "plan")]) == 0

    def command(self, *options: str) -> list[str]:
        folders = ["--out", str(self.out), "--work", str(self.work)]
        return ["/bin/bash", str(SCRIPT), str(self.list), *folders, *options]

    def run(self, *options: str) -> subprocess.CompletedProcess:
        return subprocess.run(
            self.command(*options), env=self.env, capture_output=True, text=True, timeout=HANG_S
        )

    def start(self, *options: str, sigint=signal.SIG_DFL) -> subprocess.Popen:
        """Start it without waiting. Its Ctrl-C does not depend on how pytest was started:
        a shell starts background jobs with SIGINT ignored, and bash cannot undo that."""
        process = subprocess.Popen(
            self.command(*options),
            env=self.env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
            preexec_fn=lambda: signal.signal(signal.SIGINT, sigint),
        )
        self.started.append(process)
        return process

    def close(self) -> None:
        """Leave nothing running, also when the test failed."""
        (self.fake / "go").touch()
        for process in self.started:
            if process.poll() is None:
                process.kill()  # its watcher then ends the command
            process.communicate(timeout=HANG_S)

    def calls(self, start: str = "") -> list[str]:
        lines = (self.fake / "calls").read_text().splitlines()
        return [line for line in lines if line.startswith(start)]

    def history(self) -> list[dict[str, str]]:
        names = "block attempt result cells total contended before peak after seconds gates note"
        lines = (self.out / "blocks.tsv").read_text().splitlines()
        return [dict(zip(names.split(), line.split("\t"), strict=True)) for line in lines]

    def results(self) -> list[tuple[str, str]]:
        return [(row["block"], row["result"]) for row in self.history()]

    def summary(self) -> str:
        return (self.out / "summary.md").read_text()


@pytest.fixture
def checker(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    return importlib.import_module("quiet_session_list")


@pytest.fixture
def session(tmp_path, repo, checker) -> Iterator[Session]:
    session = Session(tmp_path, repo, checker)
    yield session
    session.close()


def test_a_failed_cell_stops_nothing_and_what_finished_is_analysed(session):
    session.planned(
        sweep_block("one", gates="configs/gates/gates.yaml"),
        {"name": "check", "command": "false\necho not reached", "minutes": 1},
        sweep_block("two", gates="configs/gates/gates.yaml"),
    )
    (session.fake / "fail-one-1").touch()
    (session.fake / "stacks" / "rover-link").touch()

    result = session.run()

    assert result.returncode == 1, result.stdout + result.stderr
    assert session.results() == [("one", "failed"), ("check", "failed"), ("two", "ok")]
    one, _, two = session.history()
    assert (one["cells"], one["total"], two["cells"], two["total"]) == ("1", "2", "2", "2")
    assert one["gates"] == "GATES: 1/1 PASSED (incomplete data)"
    assert len((session.out / "results/one/summary.csv").read_text().splitlines()) == 2
    summary = session.summary()
    assert "with FAILURES in: one check" in summary
    assert "1 of 2 cells have no result" in summary
    assert "cell c1 failed: no router" in summary
    assert "not reached" not in (session.out / "logs/check.1.log").read_text()

    # The sweeps were told to resume, to wait for quiet and to use their own stack.
    sweeps = session.calls("rover-link sweep")
    assert len(sweeps) == 2
    env = (session.fake / "env-two").read_text()
    assert "RL_WAIT_QUIET=5\n" in env and "RL_WAIT_QUIET_MAX_S=1800\n" in env
    assert all(" --reps 1 --resume" in call for call in sweeps)
    # Built once, on the commit that is recorded.
    assert len(session.calls("make image")) == 1
    facts = json.loads((session.out / "session.json").read_text())
    assert len(facts["commit"]) == 40 and facts["image_id"] == "sha256:built"
    assert (facts["docker_version"], facts["docker_cpus"]) == ("29.6.1", 10)
    # Nothing big, and nothing raw.
    kinds = {path.suffix for path in session.out.rglob("*") if path.is_file()}
    assert kinds <= {".csv", ".json", ".md", ".txt", ".log", ".tsv", ".yaml", ""}
    assert (session.out / "results/two/c1/tuned/rep01/condition.json").is_file()
    assert session.calls("caffeinate")

    # Only the session's own stack was brought down.
    assert os.listdir(session.fake / "stacks") == ["rover-link"]
    downs = [call for call in session.calls("docker") if " down" in call]
    assert downs and all(call.startswith("docker compose -p rl-quiet-") for call in downs)
    assert not [call for call in session.calls("docker") if "prune" in call or " rm" in call]

    # Resuming measures the missing cell only, and keeps the first attempt in the history.
    (session.fake / "fail-one-1").unlink()
    (session.fake / "calls").write_text("")
    result = session.run("--resume")
    assert result.returncode == 1  # the result of the command stands
    assert session.calls("measured") == ["measured one 1"]
    assert session.calls("make") == []
    assert session.results()[3:] == [("one", "ok")]
    assert "with FAILURES in: check " in session.summary()


def start_and_hold(session: Session, *options: str, **how) -> subprocess.Popen:
    process = session.start(*options, **how)
    deadline = time.monotonic() + HANG_S
    while not (session.fake / "holding").exists():
        assert process.poll() is None, process.communicate(timeout=HANG_S)[0]
        assert time.monotonic() < deadline
        time.sleep(0.01)
    return process


@pytest.mark.parametrize(
    ("sent", "code"), [(signal.SIGINT, 130), (signal.SIGTERM, 143), (signal.SIGKILL, -9)]
)
def test_stop_and_resume(session, sent, code):
    session.planned(sweep_block("one"), sweep_block("two"), sweep_block("three"))
    (session.fake / "hold-two-2").touch()
    (session.fake / "stacks" / "rover-link").touch()

    process = start_and_hold(session)
    assert len(os.listdir(session.fake / "stacks")) == 2
    refused = session.run("--resume")
    assert refused.returncode == 2 and "is using" in refused.stderr
    process.send_signal(sent)
    output = process.communicate(timeout=HANG_S)[0]

    assert process.returncode == code, output
    deadline = time.monotonic() + HANG_S  # after SIGKILL the watcher cleans up a moment later
    while len(os.listdir(session.fake / "stacks")) > 1 and time.monotonic() < deadline:
        time.sleep(0.02)
    assert os.listdir(session.fake / "stacks") == ["rover-link"]
    if sent != signal.SIGKILL:
        assert session.results() == [("one", "ok"), ("two", "interrupted")]
        assert "stopped, not finished" in session.summary()
        assert "- three: not run yet" in session.summary()

    if sent == signal.SIGTERM:
        return  # continues like after Ctrl-C
    (session.fake / "hold-two-2").unlink()
    result = session.run("--resume")
    assert result.returncode == 0, result.stdout + result.stderr
    assert session.results() == [
        ("one", "ok"),
        ("two", "interrupted"),
        ("two", "ok"),
        ("three", "ok"),
    ]
    # Every cell was measured once, and the image was built once.
    assert len(session.calls("measured")) == len(set(session.calls("measured"))) == 6
    assert len(session.calls("make image")) == 1
    assert session.history()[1]["cells"] == "1"


def test_a_signal_before_the_project_is_known_touches_no_stack(session):
    """With an empty project name, compose takes the folder's: somebody else's stack."""
    session.planned({"name": "a", "command": "true", "minutes": 1})
    assert session.run().returncode == 0
    held = f'{HOLD}; exec /usr/bin/cksum "$@"'
    (session.tmp / "bin/cksum").write_text(f"#!/bin/bash\n{held}\n")
    (session.tmp / "bin/cksum").chmod(0o755)
    (session.fake / "calls").write_text("")
    process = start_and_hold(session, "--resume")
    process.send_signal(signal.SIGINT)
    (session.fake / "go").touch()
    output = process.communicate(timeout=HANG_S)[0]
    assert process.returncode != 0, output
    assert [call for call in session.calls("docker") if " down" in call] == []


def test_a_command_that_ended_is_not_repeated_after_a_stop(session):
    # Stopped while the stack comes down: the command has its result already.
    command = 'echo ran >> "$FAKE/calls"; touch "$FAKE/slow-down"; false'
    session.planned({"name": "check", "command": command, "minutes": 1}, sweep_block("one"))
    process = start_and_hold(session)
    process.send_signal(signal.SIGTERM)
    (session.fake / "go").touch()
    output = process.communicate(timeout=HANG_S)[0]
    assert process.returncode == 143, output
    (session.fake / "slow-down").unlink()
    result = session.run("--resume")
    assert result.returncode == 1, result.stdout
    assert session.calls("ran") == ["ran"]
    assert session.results() == [("check", "failed"), ("one", "ok")]
    assert (session.out / "results/check/block.json").exists()


def test_a_command_is_repeated_when_a_sweep_it_reads_was_measured_again(session):
    tables = """\
echo tables >> "$FAKE/calls"
if [ -e "$FAKE/hold-tables" ]; then touch "$FAKE/holding"; sleep 30; fi
cp "$RESULTS_DIR/one/summary.csv" "$RESULTS_DIR/tables/cells.csv"
"""
    block = {"name": "tables", "command": tables, "minutes": 1, "reads": ["one"]}
    session.planned(sweep_block("one"), block)

    def rows() -> int:
        return (session.out / "results/tables/cells.csv").read_text().count("c,False,x")

    (session.fake / "fail-one-1").touch()
    assert session.run().returncode == 1
    assert rows() == 1

    # Stopped after the sweep has its missing cell, but before the tables were made again.
    (session.fake / "fail-one-1").unlink()
    (session.fake / "hold-tables").touch()
    process = start_and_hold(session, "--resume")
    process.send_signal(signal.SIGTERM)
    output = process.communicate(timeout=20)[0]
    assert process.returncode == 143, output
    # Until then the summary says that the tables lack a cell.
    assert "- tables: its results are older than those of a sweep it reads" in session.summary()
    (session.fake / "hold-tables").unlink()

    result = session.run("--resume")
    assert result.returncode == 0, result.stdout + result.stderr
    assert rows() == 2
    assert "are older than" not in session.summary()
    assert session.results()[2:] == [("one", "ok"), ("tables", "interrupted"), ("tables", "ok")]

    # Nothing has changed since, so nothing is repeated.
    assert session.run("--resume").returncode == 0
    assert session.calls("tables") == ["tables"] * 3

    # A table of the sweep that was made again by hand is a change too.
    with open(session.work / "results/one/summary.csv", "a") as handle:
        handle.write("c,False,x\n")
    session.run("--resume")
    assert rows() == 3


def test_a_stack_that_stays_is_a_failure(session):
    session.planned({"name": "a", "command": 'touch "$FAKE/fail-down"', "minutes": 1})
    result = session.run()
    assert result.returncode == 1, result.stdout
    assert session.results() == [("a", "ok")]
    assert "- a: its stack could not be brought down" in session.summary()
    assert "every block ran to its end" not in session.summary()
    # Nothing is left once it is gone.
    (session.fake / "fail-down").unlink()
    assert session.run("--resume").returncode == 0
    assert "could not be brought down" not in session.summary()


def test_every_session_has_an_image_of_its_own(session):
    # With one name for all, a second session's build takes the first one's image away.
    session.planned({"name": "a", "command": "true", "minutes": 1})
    assert session.run().returncode == 0
    session.out, session.work = session.tmp / "out2", session.tmp / "work2"
    assert session.run().returncode == 0
    names = [call.split()[2] for call in session.calls("make image")]
    assert len(set(names)) == 2
    assert all(name.startswith("RL_IMAGE=rover-link:quiet-") for name in names)


def test_a_session_started_in_the_background_interrupts_its_sweep(session):
    """Shells start background jobs with Ctrl-C ignored, and children inherit that.

    A sweep that ignores it would go on measuring while the tools it runs in the
    same process group are gone, and could call the damaged cell finished.
    """
    session.planned(sweep_block("one"))
    (session.fake / "hold-one-1").touch()

    process = start_and_hold(session, sigint=signal.SIG_IGN)
    process.send_signal(signal.SIGTERM)
    output = process.communicate(timeout=HANG_S)[0]

    assert process.returncode == 143, output
    assert "INTERRUPTED" in (session.out / "logs/one.1.log").read_text()


def test_a_busy_machine(session):
    session.planned(
        # The load rises during the first block and falls while the next one waits.
        {"name": "busy", "command": SET_LOAD.format("7.25") + "; sleep 0.6", "minutes": 1},
        {"name": "calm", "command": "true", "minutes": 1},
    )
    (session.fake / "loads").write_text("5.00\n")
    result = session.run()
    assert result.returncode == 2
    assert "REFUSED: the 1-minute load is 5.00, it must be below 5" in result.stderr
    assert not session.out.exists() and not session.work.exists()

    (session.fake / "loads").write_text("4.99\n")
    (session.fake / "linux").touch()
    session.env["RLS_WAIT_MAX_S"] = "0"
    result = session.run()
    assert result.returncode == 1
    assert session.results() == [("busy", "ok"), ("calm", "not run")]
    busy = session.history()[0]
    assert (busy["before"], busy["peak"], busy["after"]) == ("4.99", "7.25", "7.25")
    attempt = json.loads((session.out / "results/busy/block.json").read_text())["attempts"][0]
    assert (attempt["load_before"], attempt["load_peak"]) == (4.99, 7.25)
    assert "- calm: not run: the machine was not quiet within 0 s" in session.summary()

    # Later the machine calms down while the block is waiting.
    (session.fake / "loads").write_text("4.00\n4.00\n" + "9.00\n" * 5 + "2.00\n")
    session.env["RLS_WAIT_MAX_S"] = "60"
    result = session.run("--resume")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "calm: waiting, the load is 9.00 and must be below 5" in result.stdout
    assert session.results()[2:] == [("calm", "ok")]
    assert session.history()[2]["before"] == "2.00"


def test_a_bad_list_is_refused_before_anything_runs(session):
    first = {"name": "first", "command": 'echo ran >> "$FAKE/calls"', "minutes": 1}
    session.blocks(first, sweep_block("missing"), sweep_block("broken"))
    result = session.run()
    assert result.returncode == 2, result.stdout
    # Every problem at once, not one per try.
    assert "block 2 (missing): configs/sweeps/missing.yaml does not exist" in result.stderr
    assert "block 3 (broken): configs/sweeps/broken.yaml does not load" in result.stderr
    assert session.calls("make") == session.calls("ran") == session.calls("measured") == []
    # The corrected list can be started the same way.
    assert not session.out.exists() and not session.work.exists()


@pytest.mark.parametrize(
    ("block", "reason"),
    [
        (sweep_block("two", gates="configs/gates/no.yaml"), "configs/gates/no.yaml does not exist"),
        (sweep_block("two", gates="configs/gates/broken.yaml"), "'teleop_p95' is not a column"),
        (sweep_block("two", gates="configs/gates/misspelt.yaml"), "checks.0.scop: Extra inputs"),
        (sweep_block("two", gate="configs/gates/gates.yaml"), "gate: Extra inputs"),
        (sweep_block("two", compose=["docker/no.yaml"]), "docker/no.yaml does not exist"),
        ({"name": "two", "sweep": "a/../../two.yaml", "reps": 1}, "stay inside the repository"),
        ({"name": "two", "sweep": "/tmp/two.yaml", "reps": 1}, "sweep: String should match"),
        ({"name": "two", "sweep": "configs/sweeps/two.yaml"}, "reps: Field required"),
        ({"name": "two", "command": "true"}, "minutes: Field required"),
        ({"name": "one", "command": "true", "minutes": 1}, "two blocks are called one"),
        (
            {"name": "two", "command": "true", "minutes": 1, "reads": ["one", "tow"]},
            "block 2: reads: no sweep before it is called tow",
        ),
    ],
)
def test_list_problems(session, repo, checker, monkeypatch, capsys, block, reason):
    monkeypatch.chdir(repo)
    session.blocks(sweep_block("one"), block)
    assert checker.main([str(session.list), "--write", str(session.work)]) == 2
    assert reason in capsys.readouterr().err
    assert not session.work.exists()


def test_the_plan_warns_about_gates_that_cannot_pass(session, repo, checker, monkeypatch, capsys):
    monkeypatch.chdir(repo)
    session.blocks(sweep_block("one", gates="configs/gates/other.yaml"))
    assert checker.main([str(session.list)]) == 0
    out = capsys.readouterr().out
    assert "note: G1 will fail: the sweep has no z tuned" in out
    assert "note: G2 will fail unless a command writes $RESULTS_DIR/one/bypass.json" in out


def test_a_dry_run_changes_nothing(session):
    session.list.write_text((ROOT / "configs/sweeps/quiet/example.yaml").read_text())
    before = sorted(session.tmp.rglob("*"))
    result = session.run("--dry-run")
    assert result.returncode == 0, result.stderr
    assert sorted(session.tmp.rglob("*")) == before
    assert session.calls("docker") == session.calls("make") == []
    assert [call.split()[1] for call in session.calls("uv")] == ["run"]
    assert "1. bypass " in result.stdout
    # 12 x (5 + 30 + 2 + 12.2) s and two one-way delays per cell.
    assert "9.9 min  12 cells of configs/sweeps/quick.yaml, reps 1" in result.stdout
    assert "Expected: 12 min (0.2 h)" in result.stdout


@pytest.mark.parametrize(
    ("values", "count"),
    [(["False", "False"], "0"), (["False", "True"], "1"), (["", "False", "unknown"], "2")],
)
def test_a_cell_counts_as_contended_unless_it_says_it_is_not(tmp_path, values, count):
    table = tmp_path / "summary.csv"
    table.write_text("condition_id,contended,note\n" + "".join(f"c,{v},x\n" for v in values))
    lib = Path(__file__).resolve().parents[2] / "scripts" / "lib.sh"
    shell = ["bash", "-c", '. "$1"; contended_cells "$2"', "-", str(lib), str(table)]
    assert subprocess.run(shell, capture_output=True, text=True).stdout.strip() == count


def test_gates_and_contended_cells_are_shown_but_are_not_errors(session):
    session.planned(sweep_block("one", gates="configs/gates/gates.yaml"))
    (session.fake / "gates").write_text("FAIL G1 p95 500 <= 400\nGATES: 0/1 PASSED\n")
    (session.fake / "contended").write_text("True")
    result = session.run()
    assert result.returncode == 0, result.stdout + result.stderr
    assert "Not everything is fine" in session.summary()
    assert "- one: gate failed: G1 p95 500 <= 400" in session.summary()
    assert "- one: contended cells: 2" in session.summary()
    assert "GATES: 0/1 PASSED" in result.stdout


def test_a_failed_analysis_leaves_no_old_table(session):
    session.planned(sweep_block("one", gates="configs/gates/gates.yaml"))
    (session.fake / "fail-one-2").touch()
    assert session.run().returncode == 1
    assert (session.out / "results/one/summary.csv").exists()
    (session.work / "results/one/summary_phase2.csv").write_text("condition_id\n")
    (session.fake / "fail-one-2").unlink()
    (session.fake / "fail-analysis").touch()
    result = session.run("--resume")
    assert result.returncode == 1
    assert not (session.out / "results/one/summary.csv").exists()
    assert not (session.out / "results/one/summary_phase2.csv").exists()
    assert not (session.out / "results/one/gates.txt").exists()
    assert "the analysis failed" in session.summary()


def test_a_session_never_mixes_two_versions(session):
    session.planned(
        {"name": "edit", "command": "echo '# x' >> configs/sweeps/one.yaml", "minutes": 1},
        sweep_block("one"),
    )
    # The clone no longer matches its commit, so nothing more may be measured on it.
    assert session.run().returncode == 1
    assert session.results() == [("edit", "ok"), ("one", "not run")]
    assert session.calls("measured") == []
    assert "files of the clone were changed:  M configs/sweeps/one.yaml" in session.summary()

    assert "Use --resume" in session.run().stderr
    (session.fake / "image").write_text("sha256:other\n")
    assert "no longer the image" in session.run("--resume").stderr
    session.blocks(sweep_block("one"))
    assert "the list is not the one" in session.run("--resume").stderr


def test_a_command_on_a_busy_machine_is_pointed_out(session):
    """The load is known to be low only before it starts. A blackout check at 91 says nothing."""
    busy = f"{SET_LOAD}; sleep 0.6; {SET_LOAD.format('1.50')}"
    session.planned(
        {"name": "loud", "command": busy.format("91.00"), "minutes": 1},
        {"name": "calm", "command": busy.format("7.90"), "minutes": 1},
        sweep_block("one"),
        # Working out tables is allowed to be work.
        {"name": "tables", "command": busy.format("91.00"), "minutes": 1, "reads": ["one"]},
    )
    assert session.run().returncode == 0
    assert "- loud: ran on a busy machine (load up to 91.00)" in session.summary()
    assert session.summary().count("ran on a busy machine") == 1
    assert "Not everything is fine" in session.summary()


def test_a_session_needs_free_space(session):
    session.planned(
        {"name": "fills", "command": 'echo 4000000 > "$FAKE/free"', "minutes": 1},
        sweep_block("one"),
    )
    (session.fake / "free").write_text("14000000")
    result = session.run()
    assert result.returncode == 2
    assert "REFUSED: 13 GB free" in result.stderr and "needs 15" in result.stderr
    assert not session.out.exists() and not session.work.exists()

    (session.fake / "free").write_text("50000000")
    assert session.run().returncode == 1
    assert session.results() == [("fills", "ok"), ("one", "not run")]
    assert "- one: not run: only 3 GB free" in session.summary()

    # Less than for a new session is enough to go on.
    (session.fake / "free").write_text("6000000")
    assert session.run("--resume").returncode == 0
    assert session.results()[2:] == [("one", "ok")]


def test_a_block_whose_line_was_lost_runs_again(session):
    """A full disk can lose the line in the history and still leave the marker."""
    session.planned({"name": "a", "command": "echo ran >> $FAKE/calls", "minutes": 1})
    assert session.run().returncode == 0
    (session.out / "blocks.tsv").write_text("")
    result = session.run("--resume")
    assert result.returncode == 0, result.stdout + result.stderr
    assert session.results() == [("a", "ok")]
    assert len(session.calls("ran")) == 2


def test_an_empty_saved_setting_is_refused(session):
    """Without a project name Compose takes the folder's, which is the everyday stack."""
    session.planned({"name": "a", "command": "echo ran >> $FAKE/calls", "minutes": 1})
    assert session.run().returncode == 0
    (session.work / "state/project").write_text("")
    result = session.run("--resume")
    assert result.returncode == 2
    assert "the saved project of this session is empty" in result.stderr


def test_there_has_to_be_a_session_to_resume(session):
    session.planned({"name": "a", "command": "true", "minutes": 1})
    result = session.run("--resume")
    assert result.returncode == 2
    assert f"there is no session in {session.out} to resume" in result.stderr
    assert not session.out.exists() and not session.work.exists()


def test_cells_that_cannot_be_counted_are_missing(tmp_path):
    """A failed write once put a load into the number of cells, and the block was "ok"."""
    script = (ROOT / "scripts" / "quiet-session.sh").read_text()
    body = script[script.index("count_cells() {") :]
    body = body[: body.index("\n}\n") + 3]
    shell = body + '\ngrep() { printf "2\\n1.50\\n"; }\ncount_cells\necho "[$DONE_CELLS]"'
    done = subprocess.run(["bash", "-c", shell], capture_output=True, text=True)
    assert done.stdout == "[0]\n"


FAKE_DATE = r"""#!/bin/bash
now=$(/bin/date "$@")
[ "$1" != +%s ] || now=$((now + $(<"$FAKE/jump")))
echo "$now"
"""


def test_a_silent_command_is_stopped(session):
    # The limit is three times the expected time and ten minutes; the clock is moved.
    session.planned({"name": "stuck", "command": f"sleep {2 * HANG_S}", "minutes": 1})
    (session.tmp / "bin/date").write_text(FAKE_DATE)
    (session.tmp / "bin/date").chmod(0o755)
    (session.fake / "jump").write_text("0")
    process = session.start()
    # Once the block is running: one sample before the command and two by the watcher,
    # which has then noted when the silence began.
    running, samples = session.work / "state/running", session.work / "state/loads"
    deadline = time.monotonic() + HANG_S
    while not running.exists() or len(samples.read_text().splitlines()) < 3:
        assert process.poll() is None and time.monotonic() < deadline
        time.sleep(0.02)
    (session.fake / "jump").write_text("2000")
    process.communicate(timeout=HANG_S)
    assert process.returncode == 1
    assert session.results() == [("stuck", "failed")]
    assert "printed nothing for too long" in session.summary()


def test_an_empty_plan_is_not_a_success(session):
    session.planned({"name": "a", "command": "true", "minutes": 1})
    (session.fake / "plan" / "rows").write_text("")
    result = session.run()
    assert result.returncode == 2
    assert "the plan is empty" in result.stderr


def test_the_everyday_stack_is_not_a_session(session):
    session.planned({"name": "a", "command": "true", "minutes": 1})
    session.env["RLS_PROJECT"] = "rover-link"
    assert "must not be rover-link" in session.run().stderr
    assert not session.out.exists()
