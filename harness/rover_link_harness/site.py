"""Static demo page for GitHub Pages (ship plan item 3).

``python -m rover_link_harness.site results/published --out _site`` renders one
self-contained page from a published results directory: the resume line, an
iframe of the hosted Rerun viewer playing ``demo.rrd``, the three comparison
plots and the gate-condition results table. The page has no external CSS or
JavaScript; only the viewer iframe and the image files it copies.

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
import os
import re
import shutil
import subprocess
import sys
from dataclasses import dataclass
from importlib.metadata import version as package_version
from pathlib import Path
from statistics import median
from string import Template
from typing import Any
from urllib.parse import quote

from rover_link_harness import plots, publish, report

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


def _median(rows: list[dict], column: str, fmt: str) -> str:
    values = [float(row[column]) for row in rows]
    if not values:
        return "–"
    if any(value != value for value in values):
        return "nan"
    return fmt.format(median(values))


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


def table_cells(rows: list[dict]) -> list[list[str]]:
    """One row of display strings per condition and profile, clean to degraded."""
    conditions = {str(row.get("condition_id")) for row in rows}
    ordered = sorted(conditions, key=lambda condition: publish.condition_order(rows, condition))
    out: list[list[str]] = []
    for condition_id in ordered:
        condition_rows = [row for row in rows if str(row.get("condition_id")) == condition_id]
        first = condition_rows[0]
        for profile in publish.PROFILES:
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
    header = "".join(f"<th>{html.escape(label)}</th>" for label in table_headers())
    body = "".join(
        "<tr>" + "".join(f"<td>{html.escape(cell)}</td>" for cell in cells) + "</tr>"
        for cells in table_cells(rows)
    )
    return f"<table>\n<thead><tr>{header}</tr></thead>\n<tbody>{body}</tbody>\n</table>"


def render_plots_html() -> str:
    figures = []
    for name, caption in PLOT_CAPTIONS:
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


def render_page(
    published_dir: Path | str,
    *,
    base_url: str = "",
    version: str | None = None,
    template_path: Path | str = TEMPLATE_PATH,
    slug: str | None = None,
) -> str:
    """Render the page HTML for one published results directory."""
    directory = Path(published_dir)
    _require_published(directory)
    rows = publish.read_summary(directory)
    bypass = report.read_bypass(directory)
    reps = report.meta_count(report.read_meta(directory), "reps")
    try:
        resume = report.render_resume_line(rows, bypass)
    except ValueError as exc:
        raise SiteError(f"cannot render the resume line from {directory}: {exc}") from exc

    resolved_version = version or sdk_version()
    viewer_src = viewer_url(base_url, resolved_version)
    table_note = (
        f"Medians over {reps} repetition{'s' if reps != 1 else ''} per cell, "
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
    )
    runs = report.meta_count(report.read_meta(directory), "run_count")
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "plots").mkdir(parents=True, exist_ok=True)
    for name in publish.PLOT_FILES:
        shutil.copyfile(directory / "plots" / name, out_dir / "plots" / name)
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
