"""Static demo page for GitHub Pages (ship plan item 3).

``python -m rover_link_harness.site results/published --out _site`` renders one
self-contained page from a published results directory: the resume line, an
iframe of the hosted Rerun viewer playing ``demo.rrd``, the three comparison
plots and the gate-condition results table. The page has no external CSS or
JavaScript; only the viewer iframe and the image files it copies.

A later phase gets a section of its own once its results lie beside that
directory, and leaves no trace on the page before:

``published-failover``  an analyzed ``configs/sweeps/failover.yaml``
``published-fec``       an analyzed ``configs/sweeps/fec.yaml``
``published-handoff``   ``scenario.json`` of the handoff scenario
``published-realism``   ``configs/sweeps/realism.yaml`` with its comparison report

``python -m rover_link_harness.publish later`` fills these folders.
If such a folder exists but lacks a run, a file or a column, or holds a run that
does not count, nothing is written and the error says why.

The viewer URL embeds the running ``rerun-sdk`` version, read from the
installed package, and the recording URL is built from the Pages base URL
(``--base-url``, ``GITHUB_REPOSITORY`` in Actions, or the origin remote). The
template keeps the ``.j2`` name the ship plan uses, but it is rendered with
:class:`string.Template`: Jinja2 is not a project dependency and no dependency
may be added for one page.
"""

from __future__ import annotations

import argparse
import html
import json
import math
import os
import re
import shutil
import subprocess
import sys
from collections import Counter
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from importlib.metadata import version as package_version
from pathlib import Path
from statistics import median
from string import Template
from typing import Any
from urllib.parse import quote

import pandas as pd
import yaml

from rover_link_harness import plots, publish, report
from rover_link_harness.analysis import FAILOVER_FILE
from rover_link_harness.failover import CONTROL_RADIO, VIDEO_RADIO
from rover_link_harness.sweep import Matrix, load_matrix

SDK_PACKAGE = "rerun-sdk"
VIEWER_URL = "https://app.rerun.io/version/{version}/?url={recording}"
RRD_NAME = "demo.rrd"
TEMPLATE_PATH = Path(__file__).resolve().parent / "templates" / "site.html.j2"
SUMMARY_FILE = publish.SUMMARY_FILE
META_FILE = publish.META_FILE
TITLE = "Rover Link — emulated rover link demo"
PLOT_CAPTIONS: tuple[tuple[str, str], ...] = (
    (
        plots.TELEOP_PLOT,
        "Teleop p95 vs packet loss at 100 ms delay and a 2000 kbit/s cap: "
        "stock profile vs Rover Link.",
    ),
    (
        plots.VIDEO_PLOT,
        "Video stall percentage vs the rate cap at 5% loss and 100 ms delay: "
        "stock profile vs Rover Link.",
    ),
    (
        plots.TELEMETRY_PLOT,
        "Telemetry delivery vs packet loss at 100 ms delay and a 2000 kbit/s cap: "
        "stock profile vs Rover Link.",
    ),
)
SWEEPS_DIR = Path(__file__).resolve().parents[2] / "configs" / "sweeps"
SCENARIO_FILE = "scenario.json"
SCENARIO_NAME = "autonomy_handoff"
REALISM_FILE = "summary_realism.csv"
WINDOWS_FILE = "windows_realism.csv"
REALISM_PLOT = "static_vs_trace.png"
COMPARISON_HEADING = "## Static sweep vs trace-driven"
RUNS_HEADING = "### Each trace and scenario"
UNQUOTABLE = "Do not quote these numbers"
# Column of the runs table in report.md, column of the results, and its digits there.
REPORTED = (
    ("teleop p95 ms", "teleop_p95_ms", 0),
    ("teleop delivery", "teleop_delivery", 3),
    ("telemetry delivery", "telemetry_delivery", 3),
    ("science delivery", "science_delivery", 3),
    ("video stall %", "video_stall_pct", 1),
)
# A run counts only when all of these hold.
USABLE = {"contended": False, "readback_ok": True, "bag_ok": True}
GITHUB_COM_RE = re.compile(r"github\.com[:/]+(?P<owner>[^/]+)/(?P<repo>[^/]+?)(?:\.git)?/?$")
PAGES_URL_RE = re.compile(r"https?://(?P<owner>[^.]+)\.github\.io/(?P<repo>[^/]+)/?$")


class SiteError(Exception):
    """Raised when the page cannot be rendered."""


@dataclass(frozen=True)
class SiteResult:
    out_dir: Path
    index: Path
    version: str
    viewer_src: str
    runs: int
    repo_slug: str | None


def sdk_version() -> str:
    """The installed Rerun SDK version, the only place the viewer version comes from."""
    return package_version(SDK_PACKAGE)


def normalize_base_url(url: str | None) -> str:
    value = (url or "").strip()
    return value.rstrip("/") + "/" if value else ""


def repository_slug(remote: str | None) -> str | None:
    """``owner/repo`` from a GitHub remote URL, or None."""
    if not remote:
        return None
    match = GITHUB_COM_RE.search(remote.strip())
    if match is None or match.group("repo") in ("", "."):
        return None
    return f"{match.group('owner')}/{match.group('repo')}"


def slug_from_base_url(url: str | None) -> str | None:
    """``owner/repo`` from a ``https://<owner>.github.io/<repo>/`` base URL."""
    match = PAGES_URL_RE.match(normalize_base_url(url))
    return f"{match.group('owner')}/{match.group('repo')}" if match else None


def git_remote() -> str | None:
    result = subprocess.run(
        ["git", "config", "--get", "remote.origin.url"],
        capture_output=True,
        text=True,
        check=False,
    )
    return result.stdout.strip() or None if result.returncode == 0 else None


def resolve_base_url(
    explicit: str | None = None,
    *,
    env: dict[str, str] | None = None,
    remote: str | None = None,
) -> tuple[str, str | None]:
    """Return ``(base_url, owner/repo)`` for the deployed page.

    ``--base-url`` wins; in GitHub Actions ``GITHUB_REPOSITORY`` gives
    ``owner/repo`` and the Pages site lives at ``https://<owner>.github.io/<repo>/``;
    locally the origin remote supplies the same two values. With none of them
    the recording URL stays relative and the caller warns.
    """
    if explicit:
        normalized = normalize_base_url(explicit)
        return normalized, slug_from_base_url(normalized)

    environment = os.environ if env is None else env
    repo = (environment.get("GITHUB_REPOSITORY") or "").strip()
    if repo and "/" in repo:
        owner, name = repo.split("/", 1)
        return f"https://{owner}.github.io/{name}/", repo

    slug = repository_slug(remote if remote is not None else git_remote())
    if slug:
        owner, name = slug.split("/", 1)
        return f"https://{owner}.github.io/{name}/", slug
    return "", None


def viewer_url(base_url: str, version: str, recording: str = RRD_NAME) -> str:
    """Hosted Rerun viewer URL for a recording served from ``base_url``."""
    source = f"{normalize_base_url(base_url)}{recording}" if base_url else recording
    return VIEWER_URL.format(version=version, recording=quote(source, safe=""))


def _median(
    rows: list[dict], column: str, fmt: str, pick: Callable[[list[float]], float] = median
) -> str:
    values = [float(row[column]) for row in rows]
    if not values:
        return "–"
    if any(value != value for value in values):
        return "nan"
    return fmt.format(pick(values))


def _cap(value: Any) -> str:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return "none"
    return f"{number:.0f}" if number == number else "none"


def table_headers() -> list[str]:
    return [
        "Condition",
        "Profile",
        "Loss (%)",
        "Delay (ms)",
        "Cap (kbit/s)",
        *[label for _, label, _ in publish.TABLE_COLUMNS],
    ]


def table_cells(rows: list[dict], profiles: Sequence[str] = publish.PROFILES) -> list[list[str]]:
    """One row of display strings per condition and profile, clean to degraded."""
    conditions = {str(row.get("condition_id")) for row in rows}
    ordered = sorted(conditions, key=lambda condition: publish.condition_order(rows, condition))
    out: list[list[str]] = []
    for condition_id in ordered:
        condition_rows = [row for row in rows if str(row.get("condition_id")) == condition_id]
        first = condition_rows[0]
        for profile in profiles:
            selected = [row for row in condition_rows if str(row.get("profile")) == profile]
            if not selected:
                continue
            out.append(
                [
                    condition_id,
                    profile,
                    f"{float(first.get('loss_pct') or 0.0):g}",
                    f"{float(first.get('delay_ms') or 0.0):g}",
                    _cap(first.get("rate_kbit")),
                    *[_median(selected, column, fmt) for column, _, fmt in publish.TABLE_COLUMNS],
                ]
            )
    return out


def render_table_html(rows: list[dict]) -> str:
    """HTML table of every condition in the published summary."""
    return _table_html(table_headers(), table_cells(rows))


def _table_html(headers: Sequence[str], rows: Sequence[Sequence[str]]) -> str:
    header = "".join(f"<th>{html.escape(label)}</th>" for label in headers)
    body = "".join(
        "<tr>" + "".join(f"<td>{html.escape(cell)}</td>" for cell in cells) + "</tr>"
        for cells in rows
    )
    return f"<table>\n<thead><tr>{header}</tr></thead>\n<tbody>{body}</tbody>\n</table>"


def render_plots_html(captions: Sequence[tuple[str, str]] = PLOT_CAPTIONS) -> str:
    figures = []
    for name, caption in captions:
        escaped = html.escape(caption)
        figures.append(
            f'<figure><img src="plots/{html.escape(name)}" alt="{escaped}" loading="lazy">'
            f"<figcaption>{escaped}</figcaption></figure>"
        )
    return "\n".join(figures)


def _require_published(directory: Path) -> None:
    missing = [name for name in (SUMMARY_FILE, META_FILE) if not (directory / name).is_file()]
    missing += [
        f"plots/{name}" for name in publish.PLOT_FILES if not (directory / "plots" / name).is_file()
    ]
    if missing:
        raise SiteError(f"{directory} is not a published results dir: missing {', '.join(missing)}")


def _need(folder: Path, *names: str) -> None:
    missing = [name for name in names if not (folder / name).is_file()]
    if missing:
        raise ValueError(f"missing {', '.join(missing)}")


def _rows(path: Path, columns: Sequence[str]) -> list[dict]:
    frame = pd.read_csv(path)
    missing = [column for column in columns if column not in frame]
    if missing:
        raise ValueError(f"{path.name} has no {', '.join(missing)}")
    if frame.empty:
        raise ValueError(f"{path.name} has no rows")
    return frame.to_dict("records")


def _cell(row: dict) -> tuple[str, str]:
    return str(row["condition_id"]), str(row["profile"])


def _check_usable(rows: list[dict], flags: dict[str, bool]) -> None:
    for column, wanted in flags.items():
        bad = [
            f"{'/'.join(_cell(row))}#{row['rep']}"
            for row in rows
            if str(row[column]).lower() != str(wanted).lower()
        ]
        if bad:
            runs = "run" if len(bad) == 1 else "runs"
            more = " ..." if len(bad) > 5 else ""
            raise ValueError(
                f"{column} is not {wanted} in {len(bad)} {runs}: {', '.join(bad[:5])}{more}"
            )


def _published_sweep(folder: Path, matrix: Matrix) -> tuple[list[dict], int]:
    """The rows of a sweep that covers its matrix, and how often each cell ran."""
    columns = ["condition_id", "profile", "rep", "loss_pct", "delay_ms", "rate_kbit"]
    columns += [column for column, _, _ in publish.TABLE_COLUMNS]
    rows = _rows(folder / SUMMARY_FILE, [*columns, *USABLE])
    _check_usable(rows, USABLE)
    meta = report.read_meta(folder)
    if not isinstance(meta, dict):
        raise ValueError(f"{META_FILE} is not a JSON object")
    problems = publish.check_publication(rows, meta, matrix)
    if problems:
        raise ValueError("; ".join(problems))
    return rows, report.meta_count(meta, "reps")


def _wrapped(table: str) -> str:
    return f'<div class="table-wrap">\n{table}\n</div>'


def _failover_section(folder: Path, sweeps: Path) -> tuple[str, ...]:
    matrix = load_matrix(sweeps / "failover.yaml")
    rows, reps = _published_sweep(folder, matrix)
    # What was measured, its heading, how to show it, and which value of the runs.
    columns = (
        ("failover_ms", "Small pictures after (ms)", "{:.0f}", median),
        ("failover_ms", "Small pictures, slowest (ms)", "{:.0f}", max),
        ("recovery_ms", "Full video back after (ms)", "{:.0f}", median),
        ("recovery_ms", "Full video, slowest (ms)", "{:.0f}", max),
        ("teleop_p95_before_ms", "Teleop p95 before (ms)", "{:.1f}", median),
        ("teleop_p95_outage_ms", "Teleop p95 in the outage (ms)", "{:.1f}", median),
        ("teleop_delivery_outage", "Teleop delivery in the outage", "{:.3f}", median),
        ("video_radio24_pct", "Video on the video radio (%)", "{:.1f}", median),
        ("router_restarts", "Router restarts", "{:.0f}", sum),
    )
    outages = _rows(
        folder / FAILOVER_FILE,
        ["condition_id", "profile", "rep", *(column for column, *_ in columns)],
    )
    runs = [sorted((*_cell(row), int(row["rep"])) for row in table) for table in (outages, rows)]
    if runs[0] != runs[1]:
        raise ValueError(f"{FAILOVER_FILE} and {SUMMARY_FILE} are not about the same runs")
    cells = []
    for condition in matrix.conditions:
        radios = condition.networks or {}
        for profile in matrix.profiles:
            selected = [row for row in outages if _cell(row) == (condition.id, profile)]
            loss = [f"{radios[radio].loss_pct:g}" for radio in (CONTROL_RADIO, VIDEO_RADIO)]
            cells.append(
                [
                    condition.id,
                    profile,
                    *loss,
                    *[_median(selected, column, fmt, pick) for column, _, fmt, pick in columns],
                ]
            )
    headers = ["Condition", "Profile", "Control radio loss (%)", "Video radio loss (%)"]
    headers += [heading for _, heading, _, _ in columns]
    return (
        '<p class="note">Two emulated radios: a slow one for control and a fast one for video '
        "and science. In every run the video radio goes dead for a few seconds. Small pictures "
        "should then take over on the control radio, and full video should come back afterwards. "
        f"Medians over {reps} repetitions, except the slowest switches and the router restarts, "
        "which are added up. “nan” means that a run has no such value, for example because the "
        "picture never came. Every row is emulated.</p>",
        _wrapped(_table_html(headers, cells)),
    )


def _fec_section(folder: Path, sweeps: Path) -> tuple[str, ...]:
    matrix = load_matrix(sweeps / "fec.yaml")
    rows, reps = _published_sweep(folder, matrix)
    variants = [f"{variant.profile}:{variant.name}" for variant in matrix.variants]
    small = ""
    if "tuned:fec_small" in variants:
        small = (
            "<code>tuned:fec_small</code> is <code>tuned:fec_on</code> with a smaller picture; "
            "these columns do not show what that costs. "
        )
    return (
        '<p class="note">Each video frame is sent in pieces with some spare ones, so that the '
        "base can rebuild a frame that lost a few. <code>tuned:fec_on</code> and "
        f"<code>tuned:fec_off</code> differ in nothing else. {small}Medians over {reps} "
        "repetitions per cell. Every row is emulated.</p>",
        _wrapped(_table_html(table_headers(), table_cells(rows, variants))),
    )


def _handoff_section(folder: Path, sweeps: Path) -> tuple[str, ...]:
    try:
        result = json.loads((folder / SCENARIO_FILE).read_text(encoding="utf-8"))
    except ValueError:
        result = None
    if not isinstance(result, dict):
        raise ValueError(f"{SCENARIO_FILE} is not a JSON object")
    if result.get("name") != SCENARIO_NAME:
        raise ValueError(f"{SCENARIO_FILE} is about {result.get('name')!r}, not {SCENARIO_NAME!r}")
    if result.get("contended") is not False:
        raise ValueError(f"{SCENARIO_FILE} does not say that the machine was idle (contended)")
    images = result.get("image_ids")
    versions = [result.get("git_sha"), *(images.values() if isinstance(images, dict) else [])]
    if len(versions) < 2 or not all(versions) or publish.UNKNOWN in versions:
        raise ValueError(
            f"{SCENARIO_FILE} does not say which commit and images it was measured with"
        )
    passed = result.get("passed")
    if not isinstance(passed, bool):
        raise ValueError(f"{SCENARIO_FILE} does not say whether it passed")

    def number(key: str, optional: bool = False) -> float | None:
        value = result.get(key)
        if value is None and optional and key in result:
            return None
        if (
            isinstance(value, bool)
            or not isinstance(value, int | float)
            or not math.isfinite(value)
        ):
            raise ValueError(f"{SCENARIO_FILE} has no number for {key}")
        return float(value)

    # What, its heading, the measurement, the limit and the unit.
    cells = []
    for key, limit_key, heading, unit, fmt in (
        ("took_s", "deadline_s", "Time from the start of the blackout", "s", "{:.1f}"),
        ("off_m", "tolerance_m", "Distance from the breadcrumb", "m", "{:.2f}"),
    ):
        value, limit = number(key, optional=not passed), number(limit_key)
        if passed and value > limit:
            raise ValueError(f"{SCENARIO_FILE} says passed, but {key} is over {limit_key}")
        shown = "–" if value is None else f"{fmt.format(value)} {unit}"
        cells.append([heading, shown, f"{limit:g} {unit}"])
    line, start = result.get("line"), f"SCENARIO {'PASSED' if passed else 'FAILED'}: "
    if not isinstance(line, str) or not line.startswith(start):
        raise ValueError(f"the line in {SCENARIO_FILE} does not start with {start!r}")
    return (
        '<p class="note">The simulated rover drives out of range until its link goes dead. It '
        "then has to drive itself back to its last breadcrumb, the last place where the link "
        "was good, and stay there until the operator takes over again. One emulated run; the "
        "first line is what the command printed.</p>",
        f"<p><code>{html.escape(line)}</code></p>",
        _wrapped(_table_html(["Measurement", "Result", "Limit"], cells)),
    )


def _report_table(text: str, heading: str) -> list[list[str]]:
    """The first table below a heading of ``report.md``, header first; empty without one."""
    table = []
    for line in text.partition(f"{heading}\n")[2].splitlines():
        if line.startswith("|"):
            table.append([cell.strip() for cell in line.strip("|").split("|")])
        elif table:
            break
    return [table[0], *table[2:]] if len(table) > 2 else []


def _comparison_table(text: str) -> list[list[str]]:
    table = _report_table(text, COMPARISON_HEADING)
    if not table or not {"profile", "windows", "number"} <= set(table[0]):
        raise ValueError(f"{report.REPORT_FILE} has no comparison with a static sweep")
    return table


def _reported(values: list[float], digits: int) -> str:
    """The median as the report writes it: a run without a value is worse than any other."""
    middle = median(math.inf if math.isnan(value) else value for value in values)
    return "–" if math.isinf(middle) else f"{middle:.{digits}f}"


def _check_same_runs(text: str, rows: list[dict], cells: Sequence[tuple[str, str]]) -> None:
    """Refuse a report that was written before the runs were measured again.

    ``rover-link gate`` renews the tables of the results but not the report. The
    errors in it can't be checked without the static sweep, the medians can.
    """
    if UNQUOTABLE in text:
        raise ValueError(f"{report.REPORT_FILE} says that its numbers must not be quoted")
    header, *lines = _report_table(text, RUNS_HEADING) or [[]]
    table = [dict(zip(header, line, strict=True)) for line in lines]
    shown = {(line.get("trace_id or scenario"), line.get("profile")): line for line in table}
    for cell in cells:
        if cell not in shown:
            raise ValueError(f"{report.REPORT_FILE} has no results of {'/'.join(cell)}")
        runs = [row for row in rows if _cell(row) == cell]
        now = {"reps": str(len(runs))}
        for label, column, digits in REPORTED:
            now[label] = _reported([float(row[column]) for row in runs], digits)
        for label, value in now.items():
            if shown[cell].get(label) != value:
                raise ValueError(
                    f"{report.REPORT_FILE} is not about these results: {label} of "
                    f"{'/'.join(cell)} is {shown[cell].get(label)} there and {value} in "
                    f"{REALISM_FILE}; run rover-link report --compare again"
                )


def _realism_section(folder: Path, sweeps: Path) -> tuple[str, ...]:
    matrix = yaml.safe_load((sweeps / "realism.yaml").read_text(encoding="utf-8"))
    traces = [entry["id"] if isinstance(entry, dict) else entry for entry in matrix["traces"]]
    names = [*traces, *matrix["scenarios"]]

    flags = USABLE | {"player_ok": True}
    measured = [column for _, column, _ in REPORTED]
    rows = _rows(folder / REALISM_FILE, ["condition_id", "profile", "rep", *flags, *measured])
    _check_usable(rows, flags)
    # Runs at other scaling ranges have names of their own and are extra.
    counts = Counter(_cell(row) for row in rows)
    wanted = {(name, profile): 0 for name in names for profile in matrix["profiles"]}
    wanted = {cell: counts[cell] for cell in wanted}
    reps = max(wanted.values())
    if reps < publish.MIN_REPS or min(wanted.values()) < reps:
        uneven = [f"{'/'.join(cell)}={count}" for cell, count in wanted.items() if count < reps]
        raise ValueError(
            f"every trace and scenario needs {publish.MIN_REPS} or more repetitions, "
            f"the same number for all; the most is {reps}"
            + (f", fewer have {', '.join(uneven[:5])}" if uneven else "")
        )

    meta = report.read_meta(folder)
    if not isinstance(meta, dict):
        raise ValueError(f"{META_FILE} is not a JSON object")
    times = {key: float(matrix[key]) for key in ("warmup_s", "duration_s")}
    planned = [{"condition_id": name, "profile": profile} | times for name, profile in wanted]
    problems = [*publish.check_origin(meta), *publish.check_settings(meta, planned)]
    if problems:
        raise ValueError("; ".join(problems))

    text = (folder / report.REPORT_FILE).read_text(encoding="utf-8")
    header, *errors = _comparison_table(text)
    windows = _rows(folder / WINDOWS_FILE, ["condition_id", "profile", "start_ms"])
    for profile in matrix["profiles"]:
        found = {
            (row["condition_id"], row["start_ms"])
            for row in windows
            if row["profile"] == profile and row["condition_id"] in names
        }
        lines = [dict(zip(header, cells, strict=True)) for cells in errors]
        said = [e["number"] for e in lines if (e["profile"], e["windows"]) == (profile, "all")]
        if not said:
            raise ValueError(f"{report.REPORT_FILE} has no error for {profile}")
        if said != [str(len(found))]:
            raise ValueError(
                f"{report.REPORT_FILE} counts {said[0]} windows for {profile}, "
                f"{WINDOWS_FILE} has {len(found)}"
            )
    _check_same_runs(text, rows, list(wanted))

    def count(number: int, what: str) -> str:
        return f"{number} {what}{'s' if number != 1 else ''}"

    caption = (
        "What a sweep under fixed conditions predicts for every ten seconds of a changing "
        "link, against what was measured there. On the dashed line they agree."
    )
    return (
        '<p class="note">Do fixed-condition netem sweeps predict behaviour on realistic '
        "time-varying links? The link followed public LTE mobility traces, rescaled, and "
        f"modelled drives: {count(len(traces), 'recorded trace')} and "
        f"{count(len(matrix['scenarios']), 'scenario')}, {reps} repetitions each. Every "
        "result is emulated, and none of it says how a rover's radio behaves.</p>",
        f"<div>\n{render_plots_html([(REALISM_PLOT, caption)])}\n</div>",
        _wrapped(_table_html([label[:1].upper() + label[1:] for label in header], errors)),
        '<p class="note">MAPE is the mean error of the prediction relative to what was '
        "measured; in brackets, how many windows have one.</p>",
        '<p class="note">Traces: Darijo Raca, Jason J. Quinlan, Ahmed H. Zahran and Cormac J. '
        "Sreenan, “Beyond Throughput: a 4G LTE Dataset with Channel and Context Metrics”, MMSys "
        '2018 (<a href="https://doi.org/10.5281/zenodo.1219679">data</a>, '
        '<a href="https://creativecommons.org/licenses/by/4.0/">CC BY 4.0</a>), and those '
        'distributed with <a href="https://github.com/ravinet/mahimahi/tree/master/traces">'
        "Mahimahi</a>, whose README credits Keith Winstein, Anirudh Sivaraman and Hari "
        "Balakrishnan (NSDI 2013).</p>",
    )


REALISM_DIR = "published-realism"


@dataclass(frozen=True)
class LaterPhase:
    title: str
    files: tuple[str, ...]
    render: Callable[[Path, Path], tuple[str, ...]]

    def parts(self, folder: Path, sweeps: Path) -> tuple[str, ...]:
        """The HTML of a folder of results; SiteError when they can't be shown."""
        try:
            _need(folder, *self.files)
            return self.render(folder, sweeps)
        except (KeyError, OSError, TypeError, ValueError) as exc:
            raise SiteError(f"{folder}: {exc}") from exc


# By the name of the folder beside the published results of the first phase.
LATER_PHASES: dict[str, LaterPhase] = {
    "published-failover": LaterPhase(
        "Dual radio and failover", (SUMMARY_FILE, FAILOVER_FILE, META_FILE), _failover_section
    ),
    "published-fec": LaterPhase("Video error correction", (SUMMARY_FILE, META_FILE), _fec_section),
    "published-handoff": LaterPhase("Autonomy handoff", (SCENARIO_FILE,), _handoff_section),
    REALISM_DIR: LaterPhase(
        "Realism",
        (REALISM_FILE, WINDOWS_FILE, META_FILE, report.REPORT_FILE, f"plots/{REALISM_PLOT}"),
        _realism_section,
    ),
}


def _beside(published_dir: Path, name: str) -> Path:
    return published_dir.absolute().parent / name


def render_later_phases(published_dir: Path, sweeps_dir: Path | str = SWEEPS_DIR) -> str:
    """The sections of the later phases that have results, or an empty text."""
    sections = []
    for name, phase in LATER_PHASES.items():
        folder = _beside(published_dir, name)
        if not folder.exists():
            continue
        parts = phase.parts(folder, Path(sweeps_dir))
        body = "\n".join([f"<h2>{html.escape(phase.title)}</h2>", *parts])
        sections.append(f"\n  <section>\n{body}\n  </section>\n")
    return "".join(sections)


def render_page(
    published_dir: Path | str,
    *,
    base_url: str = "",
    version: str | None = None,
    template_path: Path | str = TEMPLATE_PATH,
    slug: str | None = None,
    sweeps_dir: Path | str = SWEEPS_DIR,
) -> str:
    """Render the page HTML for one published results directory."""
    directory = Path(published_dir)
    _require_published(directory)
    rows = publish.read_summary(directory)
    bypass = report.read_bypass(directory)
    meta = report.read_meta(directory)
    reps = report.meta_count(meta, "reps")
    try:
        resume = report.render_resume_line(rows, bypass)
    except ValueError as exc:
        raise SiteError(f"cannot render the resume line from {directory}: {exc}") from exc

    resolved_version = version or sdk_version()
    viewer_src = viewer_url(base_url, resolved_version)
    label = f"{publish.WORK_IN_PROGRESS} " if (meta or {}).get("unfit") else ""
    table_note = (
        f"{label}Medians over {reps} repetition{'s' if reps != 1 else ''} per cell, "
        "for every condition in the published sweep. Every row is emulated."
    )
    viewer_note = (
        "A 60-second scripted storyline (clean → 20% loss → 500 kbit/s cap → recovery) "
        "recorded with the Rerun SDK. The hosted viewer below replays it; if it does not "
        f'load, download <a href="{html.escape(RRD_NAME)}">{html.escape(RRD_NAME)}</a> '
        "and drag it into app.rerun.io."
    )
    if slug:
        link = html.escape(f"https://github.com/{slug}")
        source = f'Source: <a href="{link}">github.com/{html.escape(slug)}</a>. '
    else:
        source = ""
    footer_links = (
        source + "Measurement definitions and caveats are in the repository's "
        "<code>README.md</code> and <code>docs/architecture.md</code>."
    )

    template = Template(Path(template_path).read_text(encoding="utf-8"))
    page = template.substitute(
        title=html.escape(TITLE),
        resume_line=html.escape(resume),
        viewer_note=viewer_note,
        viewer_src=html.escape(viewer_src),
        table_note=html.escape(table_note),
        table=render_table_html(rows),
        plots=render_plots_html(),
        later_phases=render_later_phases(directory, sweeps_dir),
        footer_links=footer_links,
    )
    if not base_url:
        print(
            "WARNING: no pages base URL (--base-url, GITHUB_REPOSITORY or a GitHub "
            "origin remote); the viewer iframe will not find the recording",
            file=sys.stderr,
        )
    return page


def site(
    published_dir: Path | str,
    out: Path | str,
    *,
    base_url: str | None = None,
    rrd: Path | str | None = None,
    version: str | None = None,
    template_path: Path | str = TEMPLATE_PATH,
    env: dict[str, str] | None = None,
    remote: str | None = None,
    sweeps_dir: Path | str = SWEEPS_DIR,
) -> SiteResult:
    """Render ``index.html`` plus its plots (and the recording) into ``out``."""
    directory = Path(published_dir)
    out_dir = Path(out)
    resolved_base, slug = resolve_base_url(base_url, env=env, remote=remote)
    page = render_page(
        directory,
        base_url=resolved_base,
        version=version,
        template_path=template_path,
        slug=slug,
        sweeps_dir=sweeps_dir,
    )
    runs = report.meta_count(report.read_meta(directory), "run_count")
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "plots").mkdir(parents=True, exist_ok=True)
    for name in publish.PLOT_FILES:
        shutil.copyfile(directory / "plots" / name, out_dir / "plots" / name)
    realism = _beside(directory, REALISM_DIR)
    if realism.exists():
        shutil.copyfile(realism / "plots" / REALISM_PLOT, out_dir / "plots" / REALISM_PLOT)
    if rrd is not None:
        recording = Path(rrd)
        if not recording.is_file():
            raise SiteError(f"recording not found: {recording}")
        shutil.copyfile(recording, out_dir / RRD_NAME)
    index = out_dir / "index.html"
    index.write_text(page, encoding="utf-8")
    return SiteResult(
        out_dir=out_dir,
        index=index,
        version=version or sdk_version(),
        viewer_src=viewer_url(resolved_base, version or sdk_version()),
        runs=runs,
        repo_slug=slug,
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m rover_link_harness.site",
        description="Render the static GitHub Pages demo page from published results.",
    )
    parser.add_argument("published_dir", metavar="PUBLISHED_DIR")
    parser.add_argument(
        "--out", metavar="DIR", required=True, help="directory to write the page into"
    )
    parser.add_argument(
        "--base-url",
        metavar="URL",
        default=None,
        help="public URL of the site (default: from GITHUB_REPOSITORY or the origin remote)",
    )
    parser.add_argument(
        "--rrd",
        metavar="FILE",
        default=None,
        help="demo recording to copy next to the page as demo.rrd",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        result = site(
            args.published_dir,
            args.out,
            base_url=args.base_url,
            rrd=args.rrd,
        )
    except (SiteError, KeyError, ValueError, FileNotFoundError) as exc:
        print(f"ERROR: {' '.join(str(exc).split())}", file=sys.stderr)
        return 1
    print(
        f"SITE: {result.index} ({result.runs} runs, viewer {result.version}, "
        f"repo {result.repo_slug or 'unknown'})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
