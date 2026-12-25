"""Check the list of a quiet session and work out its plan.

Run by ``quiet-session.sh`` in the root of the checkout that will be measured,
so every sweep and gates file is loaded by the code that is going to use it.
Prints the plan. With ``--write DIR`` it also leaves ``rows`` there, one line
per block for the shell to read, one script per command block, and for a command
that reads sweeps their names in ``reads/<block>``.
"""

from __future__ import annotations

import argparse
import inspect
import sys
from pathlib import Path
from typing import Annotated

import yaml
from pydantic import AfterValidator, BaseModel, ConfigDict, Field, ValidationError
from rover_link_harness import sweep
from rover_link_harness.failover import FAILOVER_COLUMNS
from rover_link_harness.gates import load_gates
from rover_link_harness.schemas import SUMMARY_COLUMNS

# Starting and stopping the stack around one cell, measured on the Mac.
CELL_OVERHEAD_S = 12.2
BYPASS_FILE = "bypass.json"
OPERATORS = {"between", "<", "<=", ">", ">=", "==", "!="}

Name = Annotated[str, Field(pattern=r"^[a-z0-9][a-z0-9_-]*$")]


def inside_the_checkout(path: str) -> str:
    if ".." in Path(path).parts:
        raise ValueError("must stay inside the repository")
    return path


# Relative, and free of anything the shell could trip over.
RepoPath = Annotated[
    str, Field(pattern=r"^[A-Za-z0-9_][A-Za-z0-9._/-]*$"), AfterValidator(inside_the_checkout)
]


class SweepBlock(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)

    name: Name
    sweep: RepoPath
    reps: int = Field(ge=1)
    gates: RepoPath | None = None
    compose: list[RepoPath] = []


class CommandBlock(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)

    name: Name
    command: str = Field(min_length=1)
    minutes: float = Field(gt=0, allow_inf_nan=False)
    reads: list[Name] = []


class ListError(Exception):
    pass


def read_yaml(path: Path) -> object:
    try:
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ListError(f"{path}: {exc.strerror}") from None
    except (yaml.YAMLError, UnicodeDecodeError) as exc:
        raise ListError(f"{path} is not valid YAML: {' '.join(str(exc).split())}") from None


def read_blocks(path: Path) -> list[SweepBlock | CommandBlock]:
    data = read_yaml(path)
    if not isinstance(data, dict) or set(data) != {"blocks"} or not data["blocks"]:
        raise ListError("the list needs one key, 'blocks', with at least one block")
    if not isinstance(data["blocks"], list):
        raise ListError("'blocks' must be a list")
    blocks: list[SweepBlock | CommandBlock] = []
    for number, entry in enumerate(data["blocks"], 1):
        if not isinstance(entry, dict) or ("sweep" in entry) == ("command" in entry):
            raise ListError(f"block {number} needs either 'sweep' or 'command'")
        kind = SweepBlock if "sweep" in entry else CommandBlock
        try:
            blocks.append(kind.model_validate(entry))
        except ValidationError as exc:
            problems = "; ".join(
                f"{'.'.join(map(str, error['loc']))}: {error['msg']}" for error in exc.errors()
            )
            raise ListError(f"block {number}: {problems}") from None
    names = [block.name for block in blocks]
    for name in names:
        if names.count(name) > 1:
            raise ListError(f"two blocks are called {name}")
    sweeps: set[str] = set()
    for number, block in enumerate(blocks, 1):
        if isinstance(block, SweepBlock):
            sweeps.add(block.name)
        elif not sweeps.issuperset(block.reads):
            unknown = ", ".join(name for name in block.reads if name not in sweeps)
            raise ListError(f"block {number}: reads: no sweep before it is called {unknown}")
    return blocks


def load_cells(block: SweepBlock) -> tuple[list[sweep.CellSpec], float]:
    """The cells of a sweep block and how long they should take."""
    path = Path(block.sweep)
    if not path.is_file():
        raise ListError(f"{path} does not exist")
    try:
        if not hasattr(sweep, "QuietWait"):
            raise ListError("the sweep command of this version cannot wait for a quiet machine")
        matrix = sweep.load_matrix(path)
        cells = sweep.expand_cells(matrix, reps=block.reps)
    except (ValueError, OSError, yaml.YAMLError) as exc:
        raise ListError(f"{path} does not load: {' '.join(str(exc).split())}") from None
    if not cells:
        raise ListError(f"{path} has no cells")
    folders = [cell.relpath() for cell in cells]
    if len(set(folders)) != len(folders):
        raise ListError(f"{path} lists the same cell twice")
    seconds = sum(
        matrix.warmup_s
        + matrix.duration_s
        + 2.0  # the runner's grace period: 2 s + 2 x delay
        + 2.0 * cell.params.delay_ms / 1000.0
        + CELL_OVERHEAD_S
        for cell in cells
    )
    return cells, seconds


def check_gate(gate: object, block: SweepBlock, cells: list[sweep.CellSpec]) -> list[str]:
    """Refuse a gate that cannot be evaluated; return notes on ones that cannot pass."""
    if not isinstance(gate, dict) or "id" not in gate:
        raise ListError(f"{block.gates}: every gate needs an id")
    name = gate["id"]

    def wrong(what: str) -> ListError:
        return ListError(f"{block.gates}: gate {name}: {what}")

    def check_op(spec: object, needs_value: bool = True) -> None:
        if not isinstance(spec, dict) or spec.get("op") not in OPERATORS:
            raise wrong("needs an 'op' that the harness knows")
        if needs_value and "value" not in spec:
            raise wrong("needs a 'value'")
        if spec["op"] == "between" and (
            not isinstance(spec.get("value"), list) or len(spec["value"]) != 2
        ):
            raise wrong("'between' needs a value with two numbers")

    if "bypass" in gate:
        if not isinstance(gate["bypass"], dict) or not gate["bypass"]:
            raise wrong("'bypass' must name at least one field")
        for spec in gate["bypass"].values():
            check_op(spec)
        return [f"{name} will fail unless a command writes $RESULTS_DIR/{block.name}/{BYPASS_FILE}"]
    checks = gate.get("checks")
    if not isinstance(checks, list) or not checks:
        raise wrong("needs 'checks' or 'bypass'")
    columns = {*SUMMARY_COLUMNS}
    if all(cell.networks for cell in cells):
        columns |= {*FAILOVER_COLUMNS}
    measured = {(cell.condition_id, cell.profile_label()) for cell in cells}
    notes = []
    for check in checks:
        other = check.get("other_profile") if isinstance(check, dict) else None
        check_op(check, needs_value=other is None)
        if check.get("column") not in columns:
            raise wrong(f"{check.get('column')!r} is not a column of summary.csv")
        if check.get("scope", "reps") not in ("reps", "every_row"):
            raise wrong(f"unknown scope {check['scope']!r}")
        for profile in {check.get("profile"), other}:
            condition = check.get("condition")
            if not any(
                condition in (None, cell[0]) and profile in (None, cell[1]) for cell in measured
            ):
                notes.append(
                    f"{name} will fail: the sweep has no {condition or '*'} {profile or '*'}"
                )
    return notes


def check_gates(block: SweepBlock, cells: list[sweep.CellSpec]) -> list[str]:
    path = Path(block.gates or "")
    if not path.is_file():
        raise ListError(f"{path} does not exist")
    data = read_yaml(path)
    if not isinstance(data, dict) or not isinstance(data.get("gates"), list) or not data["gates"]:
        raise ListError(f"{path} does not load: it needs a list called 'gates'")
    if data.get("agg", "median") != "median":
        raise ListError(f"{path}: unknown agg {data['agg']!r}")
    notes = [note for gate in data["gates"] for note in check_gate(gate, block, cells)]
    try:
        load_gates(path)
    except ValueError as exc:
        raise ListError(str(exc)) from None
    return notes


def check_overlays(block: SweepBlock) -> None:
    for name in block.compose:
        path = Path(name)
        if not path.is_file():
            raise ListError(f"{path} does not exist")
        if not isinstance(read_yaml(path), dict):
            raise ListError(f"{path} is not a compose file")
    if block.compose:
        from rover_link_harness.cli import app
        from typer.main import get_command

        params = get_command(app).commands["sweep"].params
        options = [option for param in params for option in param.opts]
        taken = "compose_files" in inspect.signature(sweep.main).parameters
        if "--compose" not in options or not taken:
            raise ListError("compose overlays: the sweep command of this version cannot use them")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("list", type=Path)
    parser.add_argument("--write", type=Path)
    args = parser.parse_args(argv)

    try:
        blocks = read_blocks(args.list)
    except ListError as exc:
        print(f"{args.list}: {exc}", file=sys.stderr)
        return 2

    rows, lines, problems = [], [], []
    total_s = 0.0
    earlier = ""  # the commands that run before the current block
    for number, block in enumerate(blocks, 1):
        if isinstance(block, CommandBlock):
            seconds = block.minutes * 60
            unit_s, cells = seconds, []
            text = " ".join(block.command.split())
            rows.append((block.name, "command", seconds, unit_s, 0, "", 0, "", ""))
            notes = []
            earlier += block.command
        else:
            try:
                cells, seconds = load_cells(block)
                notes = check_gates(block, cells) if block.gates else []
                if f"/{block.name}/{BYPASS_FILE}" in earlier:
                    notes = [note for note in notes if BYPASS_FILE not in note]
                check_overlays(block)
            except ListError as exc:
                problems.append(f"block {number} ({block.name}): {exc}")
                continue
            unit_s = seconds / len(cells)
            text = f"{len(cells)} cells of {block.sweep}, reps {block.reps}"
            text += f", gates {block.gates}" if block.gates else ", no gates"
            text += "".join(f", with {name}" for name in block.compose)
            overlays = " ".join(block.compose)
            rows.append(
                (block.name, "sweep", seconds, unit_s, len(cells), block.sweep)
                + (block.reps, block.gates or "", overlays)
            )
        total_s += seconds
        lines.append(f"  {number}. {block.name:<16} {seconds / 60:6.1f} min  {text}")
        lines += [f"     note: {note}" for note in notes]

    if problems:
        print("\n".join(problems), file=sys.stderr)
        return 2

    if args.write:
        for folder in ("commands", "reads"):
            (args.write / folder).mkdir(parents=True, exist_ok=True)
        for block in blocks:
            if isinstance(block, CommandBlock):
                # A step that fails in the middle must fail the block.
                script = f"set -euo pipefail\n{block.command.rstrip()}\n"
                (args.write / "commands" / f"{block.name}.sh").write_text(script, encoding="utf-8")
                if block.reads:
                    names = "".join(f"{name}\n" for name in block.reads)
                    (args.write / "reads" / block.name).write_text(names, encoding="utf-8")
        text = "".join(
            "|".join(f"{v:.0f}" if isinstance(v, float) else str(v) for v in row) + "\n"
            for row in rows
        )
        (args.write / "rows").write_text(text, encoding="utf-8")

    print("\n".join(lines))
    print(f"Expected: {total_s / 60:.0f} min ({total_s / 3600:.1f} h) of measuring.")
    print("Not included: clone, image build, analysis and waiting for a quiet machine.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
