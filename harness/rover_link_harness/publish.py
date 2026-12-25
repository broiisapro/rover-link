"""Publish analyzed sweep results and render the README results block.

Two module entry points, run with ``python -m rover_link_harness.publish``
(the frozen CLI is not extended)::

    publish <sweep-dir> results/published [--matrix FILE] [--allow-partial]
    later   <results-dir> results/published-<phase>
    readme  results/published README.md [--gates FILE] [--check]

``publish`` copies ``summary.csv``, ``report.md``, ``meta.json``, the three
plots and (when the sweep ran the bypass check) ``bypass.json`` into the
published directory. Before copying it refuses a set that could not back the
resume line: any row not marked as free of contention, any whose impairment was
not read back as asked or whose recording is incomplete, a set from more than one
or an unknown commit, image, backend or seed, a sweep that does not cover the
whole matrix in ``configs/sweeps/full.yaml`` (same conditions, link settings,
times, profiles and repetitions for every cell), fewer than ``MIN_REPS``
repetitions per cell, or run counts in ``meta.json`` that are missing or disagree
with ``summary.csv``. A bypass check has to have passed on an idle machine, on the
commit and image of the sweep.
Variants listed in the matrix (``tuned:<name>``) follow the same rules, but the
resume line and both tables show only the profiles themselves.
``--allow-partial`` publishes anyway, for a work-in-progress set. The published
``meta.json`` then lists the problems as ``unfit``, and the README block and the
page say that it is not a result.

``later`` does the same for a phase after the first: ``failover``, ``fec``,
``handoff`` or ``realism``. It copies what that phase's section of the demo page
needs, and refuses whatever the page would refuse to show.

``readme`` rewrites only the text between ``<!-- results:begin -->`` and
``<!-- results:end -->``: the resume line exactly as ``rover-link report
--resume-line`` prints it, followed by a compact table of the conditions the
phase-1 gates use. The block is a deterministic function of the published
files, so re-running it is a no-op and ``--check`` can fail a stale README
without writing to it.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from statistics import median
from typing import Any

import yaml

from rover_link_harness import plots
from rover_link_harness.compose import find_repo_root
from rover_link_harness.metrics import CONTENDED_LOAD_AVG, cell_settings
from rover_link_harness.report import (
    COUNT_KEYS,
    REPORT_FILE,
    meta_count,
    read_bypass,
    read_meta,
    read_summary,
    render_resume_line,
)
from rover_link_harness.sweep import Matrix, expand_cells, load_matrix

SUMMARY_FILE = "summary.csv"
META_FILE = "meta.json"
BYPASS_FILE = "bypass.json"
PLOTS_DIR = "plots"
REQUIRED_FILES: tuple[str, ...] = (SUMMARY_FILE, REPORT_FILE, META_FILE)
PLOT_FILES: tuple[str, ...] = (plots.TELEOP_PLOT, plots.VIDEO_PLOT, plots.TELEMETRY_PLOT)
BEGIN_MARKER = "<!-- results:begin -->"
END_MARKER = "<!-- results:end -->"
MIN_REPS = 3
# What a sweep writes when it could not find out its commit or image.
UNKNOWN = "unknown"
WORK_IN_PROGRESS = "Work in progress, not a result."
DEFAULT_MATRIX = Path("configs") / "sweeps" / "full.yaml"
DEFAULT_GATES = Path("configs") / "gates" / "phase1.yaml"
PROFILES: tuple[str, ...] = ("baseline", "tuned")
TABLE_COLUMNS: tuple[tuple[str, str, str], ...] = (
    ("rtt_p50_ms", "RTT p50 (ms)", "{:.1f}"),
    ("teleop_p50_ms", "Teleop p50 (ms)", "{:.1f}"),
    ("teleop_p95_ms", "Teleop p95 (ms)", "{:.1f}"),
    ("teleop_delivery", "Teleop delivery", "{:.3f}"),
    ("telemetry_delivery", "Telemetry delivery", "{:.3f}"),
    ("video_stall_pct", "Video stall (%)", "{:.1f}"),
)


class PublishError(Exception):
    """Raised when a set cannot be published or the block cannot be rendered."""


@dataclass(frozen=True)
class PublishResult:
    out_dir: Path
    files: tuple[str, ...]
    rows: int


@dataclass(frozen=True)
class ReadmeResult:
    block: str
    changed: bool


def _says(value: Any, wanted: bool) -> bool:
    """Whether a flag has this value. An empty or unknown one has neither."""
    return str(value).strip().lower() in (("true", "1") if wanted else ("false", "0"))


def _label(row: dict) -> str:
    return f"{row.get('condition_id')}/{row.get('profile')}#{row.get('rep')}"


def matrix_settings(matrix: Matrix) -> list[dict[str, Any]]:
    """How the matrix wants each condition and profile measured."""
    return [
        cell_settings(cell, matrix.warmup_s, matrix.duration_s) for cell in expand_cells(matrix)
    ]


def check_origin(meta: dict[str, Any]) -> list[str]:
    """All cells have to come from one commit, image, backend and seed, and a known one."""
    problems = []
    for key, what, how in (
        ("git_shas", "commit", "from"),
        ("image_ids", "image", "with"),
        ("backends", "backend", "with"),
        ("seeds", "seed", "with"),
    ):
        values = [str(value) for value in meta.get(key) or []]
        if not values or UNKNOWN in values:
            problems.append(f"meta.json does not say which {what} the cells were measured with")
        elif len(values) > 1:
            problems.append(f"measured {how} {len(values)} {what}s: {', '.join(values)}")
    return problems


def check_settings(meta: dict[str, Any], planned: list[dict[str, Any]]) -> list[str]:
    """Every planned cell has to have been measured as planned.

    ``planned`` may name only some of the settings; those are compared.
    """
    found: dict[tuple[str, str], list[dict]] = {}
    for measured in meta.get("settings") or []:
        found.setdefault((measured["condition_id"], measured["profile"]), []).append(measured)

    unknown, changed = [], []
    for plan in planned:
        cell = f"{plan['condition_id']}/{plan['profile']}"
        same = found.get((plan["condition_id"], plan["profile"]))
        if not same:
            unknown.append(cell)
            continue
        differ = [key for key in plan if any(each.get(key) != plan[key] for each in same)]
        if differ:
            changed.append(f"{cell} ({', '.join(differ)})")

    def some(cells: list[str]) -> str:
        return ", ".join(sorted(cells)[:5]) + (" ..." if len(cells) > 5 else "")

    problems = []
    if unknown:
        problems.append(
            f"meta.json does not have the settings of {len(unknown)} cells, "
            f"analyze again: {some(unknown)}"
        )
    if changed:
        problems.append(
            f"{len(changed)} cells were not measured as the matrix says: {some(changed)}"
        )
    return problems


def check_bypass(bypass: dict[str, Any], meta: dict[str, Any]) -> list[str]:
    """The blackout check has to have passed, on an idle machine and on the same version."""
    problems = []
    if bypass.get("passed") is not True:
        problems.append("did not pass")
    load = bypass.get("load_avg_max")
    if not _finite(load):
        problems.append("does not say how busy the machine was")
    elif float(load) > CONTENDED_LOAD_AVG:
        problems.append(f"ran on a busy machine (load {float(load):.1f})")
    for key, others, what in (
        ("git_sha", "git_shas", "commit"),
        ("image_id", "image_ids", "image"),
    ):
        if bypass.get(key) not in (meta.get(others) or []):
            problems.append(f"is from another {what} than the cells")
    return [f"{BYPASS_FILE} {problem}" for problem in problems]


def check_publication(
    rows: list[dict],
    meta: dict[str, Any],
    matrix: Matrix,
    *,
    allow_partial: bool = False,
) -> list[str]:
    """Problems that make this set unfit to publish (empty means publishable)."""
    if allow_partial:
        return []

    problems: list[str] = []
    for column, wanted, what in (
        ("contended", False, "contended cells (load average over 8, or not known, while they ran)"),
        ("readback_ok", True, "cells whose link was not impaired as asked"),
        ("bag_ok", True, "cells without a complete recording"),
    ):
        cells = [_label(row) for row in rows if not _says(row.get(column), wanted)]
        if cells:
            problems.append(
                f"{len(cells)} {what}: " + ", ".join(cells[:5]) + (" ..." if len(cells) > 5 else "")
            )
    problems += check_origin(meta)

    expected = {(cell.condition_id, cell.profile_label()) for cell in expand_cells(matrix)}
    counts = Counter((str(row.get("condition_id")), str(row.get("profile"))) for row in rows)
    missing = sorted(expected - set(counts))
    extra = sorted(set(counts) - expected)
    if missing:
        problems.append(
            f"{len(missing)} matrix cells are missing: "
            + ", ".join(f"{condition}/{profile}" for condition, profile in missing[:5])
            + (" ..." if len(missing) > 5 else "")
        )
    if extra:
        problems.append(
            f"{len(extra)} cells are not in the matrix: "
            + ", ".join(f"{condition}/{profile}" for condition, profile in extra[:5])
            + (" ..." if len(extra) > 5 else "")
        )

    present = [
        plan
        for plan in matrix_settings(matrix)
        if (plan["condition_id"], plan["profile"]) not in missing
    ]
    problems += check_settings(meta, present)

    problems += [f"meta.json has no {key}" for key in COUNT_KEYS if meta.get(key) is None]
    if meta.get("run_count") is not None and int(meta["run_count"]) != len(rows):
        problems.append(
            f"meta.json says {meta['run_count']} runs, summary.csv has {len(rows)} rows"
        )
    reps = int(meta.get("reps") or 0)
    uneven = sorted(cell for cell, count in counts.items() if count != reps)
    if reps and uneven:
        problems.append(
            f"cells have {reps} repetitions in meta.json but cell counts differ: "
            + ", ".join(
                f"{condition}/{profile}={counts[(condition, profile)]}"
                for condition, profile in uneven[:5]
            )
        )
    if reps and reps < MIN_REPS:
        problems.append(f"only {reps} repetition(s) per cell; a published set needs {MIN_REPS}")
    if meta.get("condition_count") is not None and int(meta["condition_count"]) != len(
        matrix.conditions
    ):
        problems.append(
            f"meta.json says {meta['condition_count']} conditions, "
            f"the matrix has {len(matrix.conditions)}"
        )
    return problems


def _check_inputs(source: Path) -> None:
    missing = [name for name in REQUIRED_FILES if not (source / name).is_file()]
    missing += [
        f"{PLOTS_DIR}/{name}" for name in PLOT_FILES if not (source / PLOTS_DIR / name).is_file()
    ]
    if missing:
        raise PublishError(f"{source} is not an analyzed sweep dir: missing {', '.join(missing)}")


def publish(
    source: Path | str,
    out: Path | str,
    *,
    matrix_path: Path | str | None = None,
    allow_partial: bool = False,
    repo_root: Path | str | None = None,
) -> PublishResult:
    """Copy an analyzed sweep into ``out`` after the publication checks."""
    source = Path(source)
    out = Path(out)
    root = Path(repo_root) if repo_root is not None else find_repo_root(source) or Path.cwd()
    matrix_file = Path(matrix_path) if matrix_path is not None else root / DEFAULT_MATRIX
    _check_inputs(source)
    matrix = load_matrix(matrix_file)
    rows = read_summary(source)
    meta = read_meta(source) or {}
    problems = check_publication(rows, meta, matrix)
    bypass = read_bypass(source)
    if bypass is not None:
        problems += check_bypass(bypass, meta)
    if problems and not allow_partial:
        raise PublishError(
            "refusing to publish: "
            + "; ".join(problems)
            + f" (re-run with --allow-partial to publish {source} anyway)"
        )

    out.mkdir(parents=True, exist_ok=True)
    (out / PLOTS_DIR).mkdir(parents=True, exist_ok=True)
    copied: list[str] = []
    for name in REQUIRED_FILES:
        shutil.copyfile(source / name, out / name)
        copied.append(name)
    for name in PLOT_FILES:
        shutil.copyfile(source / PLOTS_DIR / name, out / PLOTS_DIR / name)
        copied.append(f"{PLOTS_DIR}/{name}")
    if problems:
        marked = json.dumps(meta | {"unfit": problems}, indent=2, sort_keys=True)
        (out / META_FILE).write_text(marked + "\n", encoding="utf-8")
    if bypass is not None:
        shutil.copyfile(source / BYPASS_FILE, out / BYPASS_FILE)
        copied.append(BYPASS_FILE)
    elif (out / BYPASS_FILE).exists():
        # A stale bypass result would put a failsafe number from an older sweep
        # into the resume line.
        (out / BYPASS_FILE).unlink()
    return PublishResult(out_dir=out, files=tuple(copied), rows=len(rows))


def publish_later(
    source: Path | str, out: Path | str, *, sweeps_dir: Path | str | None = None
) -> PublishResult:
    """Copy the results of a later phase into the folder that the demo page reads."""
    from rover_link_harness import site  # it builds on this module

    source, out = Path(source), Path(out)
    phase = site.LATER_PHASES.get(out.name)
    if phase is None:
        raise PublishError(f"{out.name} is not one of {', '.join(site.LATER_PHASES)}")
    try:
        phase.parts(source, Path(sweeps_dir or site.SWEEPS_DIR))
    except site.SiteError as exc:
        raise PublishError(f"refusing to publish: {exc}") from exc

    copied = list(phase.files)
    if REPORT_FILE not in copied:
        if (source / REPORT_FILE).is_file():
            copied.append(REPORT_FILE)
        else:
            # What an older sweep left there does not describe these results.
            (out / REPORT_FILE).unlink(missing_ok=True)
    for name in copied:
        (out / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / name, out / name)
    return PublishResult(out_dir=out, files=tuple(copied), rows=0)


def gate_conditions(gates_path: Path | str) -> list[str]:
    """Conditions named by the gates file, in gate order, deduplicated."""
    config = yaml.safe_load(Path(gates_path).read_text()) or {}
    ids: list[str] = []
    for gate in config.get("gates", []):
        for check in gate.get("checks", []):
            condition = check.get("condition")
            if condition is not None and str(condition) not in ids:
                ids.append(str(condition))
    if not ids:
        raise PublishError(f"{gates_path} names no conditions")
    return ids


def matching_ids(rows: list[dict], gate_id: str) -> list[str]:
    """Summary condition ids that stand for a gate condition.

    The quick matrix prefixes its ids (``c03_l20_d100_r2000``) and the full
    matrix does not (``l20_d100_r2000``), so a gate condition matches a row id
    that equals it, extends it or is extended by it. That keeps one table
    renderer working for both sweeps.
    """
    found = {
        str(row.get("condition_id"))
        for row in rows
        if str(row.get("condition_id")) == gate_id
        or str(row.get("condition_id")).endswith(gate_id)
        or gate_id.endswith(str(row.get("condition_id")))
    }
    return sorted(found)


def _median_cell(rows: list[dict], column: str, fmt: str) -> str:
    values = [float(row[column]) for row in rows]
    if any(math.isnan(value) for value in values):
        return "nan"
    return fmt.format(median(values))


def _finite(value: Any) -> bool:
    if value is None or isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _cap(value: Any) -> str:
    return f"{float(value):.0f}" if _finite(value) else "none"


def condition_order(rows: list[dict], condition_id: str) -> tuple:
    """Sort key: loss, delay, then the cap from unlimited down."""
    first = next(row for row in rows if str(row.get("condition_id")) == condition_id)
    rate = first.get("rate_kbit")
    rate_key = -float(rate) if _finite(rate) else -math.inf
    return (
        float(first.get("loss_pct") or 0.0),
        float(first.get("delay_ms") or 0.0),
        rate_key,
        condition_id,
    )


def table_conditions(rows: list[dict], gates_path: Path | str) -> list[str]:
    """Gate conditions present in the sweep, ordered clean to degraded."""
    found: list[str] = []
    for gate_id in gate_conditions(gates_path):
        for condition_id in matching_ids(rows, gate_id):
            if condition_id not in found:
                found.append(condition_id)
    return sorted(found, key=lambda condition_id: condition_order(rows, condition_id))


def render_table(rows: list[dict], gates_path: Path | str) -> str:
    """Compact markdown table of the gate conditions present in ``rows``."""
    header = (
        "| Condition | Profile | Loss (%) | Delay (ms) | Cap (kbit/s) | "
        + " | ".join(label for _, label, _ in TABLE_COLUMNS)
        + " |"
    )
    divider = "|" + "|".join(["---"] * (5 + len(TABLE_COLUMNS))) + "|"
    lines = [header, divider]
    for condition_id in table_conditions(rows, gates_path):
        selected_condition = [row for row in rows if str(row.get("condition_id")) == condition_id]
        first = selected_condition[0]
        for profile in PROFILES:
            selected = [row for row in selected_condition if str(row.get("profile")) == profile]
            if not selected:
                continue
            cells = [_median_cell(selected, column, fmt) for column, _, fmt in TABLE_COLUMNS]
            lines.append(
                f"| {condition_id} | {profile} | "
                f"{float(first.get('loss_pct') or 0.0):g} | "
                f"{float(first.get('delay_ms') or 0.0):g} | "
                f"{_cap(first.get('rate_kbit'))} | " + " | ".join(cells) + " |"
            )
    if len(lines) == 2:
        raise PublishError(
            f"none of the gate conditions in {gates_path} appear in the sweep's summary.csv"
        )
    return "\n".join(lines)


def render_block(
    published_dir: Path | str,
    *,
    gates_path: Path | str = DEFAULT_GATES,
) -> str:
    """The README results block for one published results directory."""
    directory = Path(published_dir)
    rows = read_summary(directory)
    bypass = read_bypass(directory)
    meta = read_meta(directory)
    try:
        resume = render_resume_line(rows, bypass)
    except ValueError as exc:
        raise PublishError(f"cannot render the resume line from {directory}: {exc}") from exc
    try:
        reps = meta_count(meta, "reps")
    except ValueError as exc:
        raise PublishError(f"cannot render the results block from {directory}: {exc}") from exc
    label = f"**{WORK_IN_PROGRESS}** " if (meta or {}).get("unfit") else ""
    caption = (
        f"{label}Median over {reps} repetition{'s' if reps != 1 else ''} per cell. "
        "Every row is emulated (see How it's measured)."
    )
    return "\n".join([resume, "", caption, "", render_table(rows, gates_path)])


def replace_block(text: str, block: str) -> str:
    """Replace the text between the results markers, keeping everything else."""
    begin = text.find(BEGIN_MARKER)
    end = text.find(END_MARKER, begin + 1) if begin >= 0 else -1
    if begin < 0 or end < 0:
        raise PublishError(
            f"README has no {BEGIN_MARKER} ... {END_MARKER} block; add the two markers first"
        )
    head = text[: begin + len(BEGIN_MARKER)]
    tail = text[end:]
    body = block.rstrip("\n")
    return f"{head}\n{body}\n{tail}"


def readme(
    published_dir: Path | str,
    path: Path | str,
    *,
    gates_path: Path | str = DEFAULT_GATES,
    write: bool = True,
) -> ReadmeResult:
    """Rewrite the README results block; report whether it changed."""
    readme_path = Path(path)
    text = readme_path.read_text(encoding="utf-8")
    block = render_block(published_dir, gates_path=gates_path)
    updated = replace_block(text, block)
    changed = updated != text
    if write and changed:
        readme_path.write_text(updated, encoding="utf-8")
    return ReadmeResult(block=block, changed=changed)


def _repo_root() -> Path:
    return find_repo_root() or Path.cwd()


def _one_line(text: str) -> str:
    return " ".join(text.split())


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m rover_link_harness.publish",
        description="Publish a sweep's results and render the README results block.",
    )
    commands = parser.add_subparsers(dest="command", required=True)

    publish_cmd = commands.add_parser(
        "publish", help="copy an analyzed sweep into the published results directory"
    )
    publish_cmd.add_argument("sweep_dir", metavar="SWEEP_DIR")
    publish_cmd.add_argument("out_dir", metavar="OUT_DIR")
    publish_cmd.add_argument(
        "--matrix",
        metavar="FILE",
        default=None,
        help=f"matrix the set must cover (default: {DEFAULT_MATRIX})",
    )
    publish_cmd.add_argument(
        "--allow-partial",
        action="store_true",
        help="publish a contended or incomplete set (tests and work in progress)",
    )

    later_cmd = commands.add_parser(
        "later", help="copy the results of a later phase into the folder the demo page reads"
    )
    later_cmd.add_argument("results_dir", metavar="RESULTS_DIR")
    later_cmd.add_argument("out_dir", metavar="OUT_DIR")

    readme_cmd = commands.add_parser(
        "readme", help="rewrite the results block of a README from published results"
    )
    readme_cmd.add_argument("published_dir", metavar="PUBLISHED_DIR")
    readme_cmd.add_argument("readme", metavar="README")
    readme_cmd.add_argument(
        "--gates",
        metavar="FILE",
        default=None,
        help=f"gates file whose conditions the table shows (default: {DEFAULT_GATES})",
    )
    readme_cmd.add_argument(
        "--check",
        action="store_true",
        help="do not write; exit 1 when the README block is stale",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    root = _repo_root()
    try:
        if args.command == "publish":
            matrix = Path(args.matrix) if args.matrix else root / DEFAULT_MATRIX
            result = publish(
                args.sweep_dir,
                args.out_dir,
                matrix_path=matrix,
                allow_partial=bool(args.allow_partial),
                repo_root=root,
            )
            print(f"PUBLISHED: {len(result.files)} files, {result.rows} rows -> {result.out_dir}")
            return 0

        if args.command == "later":
            result = publish_later(args.results_dir, args.out_dir)
            print(f"PUBLISHED: {len(result.files)} files -> {result.out_dir}")
            return 0

        gates = Path(args.gates) if args.gates else root / DEFAULT_GATES
        result = readme(
            args.published_dir,
            args.readme,
            gates_path=gates,
            write=not args.check,
        )
        if args.check:
            if result.changed:
                print(f"README BLOCK: stale {args.readme}", file=sys.stderr)
                return 1
            print(f"README BLOCK: up to date {args.readme}")
            return 0
        state = "updated" if result.changed else "unchanged"
        print(f"README BLOCK: {state} {args.readme}")
        return 0
    except (PublishError, ValueError, FileNotFoundError) as exc:
        print(f"ERROR: {_one_line(str(exc))}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
