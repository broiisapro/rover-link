"""The static GitHub Pages demo page (ship plan item 3).

Everything is rendered from a published results directory with no network: the
fixture is the deterministic quick-sweep tree, analyzed and published first so
the page sees the same files the real site would. The workflow test parses the
YAML instead of running it. The later phases get made-up results in the layout
that the sweep, the report and the scenario command write.
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pandas as pd
import pytest
import yaml
from rover_link_harness import analysis, publish, site
from rover_link_harness.failover import FAILOVER_COLUMNS
from rover_link_harness.schemas import SUMMARY_COLUMNS
from rover_link_harness.sweep import Matrix

REPO_ROOT = Path(__file__).resolve().parents[2]
GENERATOR = Path(__file__).resolve().parent / "fixtures" / "quick_sweep" / "make_quick_sweep.py"
QUICK_MATRIX = REPO_ROOT / "configs" / "sweeps" / "quick.yaml"
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "pages.yml"
SITE_MODULE = REPO_ROOT / "harness" / "rover_link_harness" / "site.py"
TEMPLATE = REPO_ROOT / "harness" / "rover_link_harness" / "templates" / "site.html.j2"
BASE_URL = "https://broiisapro.github.io/rover-link/"

BYPASS = {
    "blackout_delivered": 0,
    "failsafe_ms": 520.0,
    "rearm_ms": 1500.0,
    "t_blackout_start_ns": 1_700_000_100_000_000_000,
    "t_blackout_end_ns": 1_700_000_105_000_000_000,
    "passed": True,
}


@pytest.fixture(scope="module")
def published(tmp_path_factory: pytest.TempPathFactory) -> Path:
    tree = tmp_path_factory.mktemp("site")
    sweep = tree / "sweep"
    subprocess.run(
        [sys.executable, str(GENERATOR), "--out", str(sweep)],
        check=True,
        capture_output=True,
    )
    (sweep / publish.BYPASS_FILE).write_text(json.dumps(BYPASS))
    assert analysis.main(directory=str(sweep)) == 0
    out = tree / "published"
    publish.publish(sweep, out, matrix_path=QUICK_MATRIX, allow_partial=True, repo_root=REPO_ROOT)
    return out


@pytest.fixture()
def recording(tmp_path: Path) -> Path:
    path = tmp_path / "demo.rrd"
    path.write_bytes(b"RRD\x00" * 512)
    return path


def render(published: Path, out: Path, **kwargs) -> site.SiteResult:
    return site.site(published, out, base_url=BASE_URL, **kwargs)


def test_site_writes_index_with_the_table_the_plots_and_the_viewer(
    published: Path, recording: Path, tmp_path: Path
) -> None:
    out = tmp_path / "_site"

    result = render(published, out, rrd=recording)

    html = result.index.read_text()
    assert result.index == out / "index.html"
    assert "<h1>Rover Link</h1>" in html
    assert html.count("<tr>") >= 13  # header + 6 conditions x 2 profiles
    for condition in ("c00_clean_d50", "c03_l20_d100_r2000", "c05_l40_d300_r1000"):
        assert condition in html
    for name in publish.PLOT_FILES:
        assert f'src="plots/{name}"' in html
        assert (out / "plots" / name).read_bytes() == (published / "plots" / name).read_bytes()
    assert (out / "demo.rrd").read_bytes() == recording.read_bytes()
    assert 'title="Rerun viewer' in html


def test_viewer_iframe_uses_the_installed_sdk_version(published: Path, tmp_path: Path) -> None:
    html = render(published, tmp_path / "site").index.read_text()

    version = site.sdk_version()
    assert f"https://app.rerun.io/version/{version}/?url=" in html
    assert html.count(f"/version/{version}/") == 1


def test_the_viewer_version_is_not_hard_coded() -> None:
    """The SDK version comes from the installed package, never from a literal."""
    for path in (SITE_MODULE, TEMPLATE):
        text = path.read_text(encoding="utf-8")
        assert re.search(r"\b\d+\.\d+\.\d+\b", text) is None, path


def test_viewer_url_encodes_the_pages_recording_url() -> None:
    url = site.viewer_url(BASE_URL, "1.2.3")

    assert url == (
        "https://app.rerun.io/version/1.2.3/"
        "?url=https%3A%2F%2Fbroiisapro.github.io%2Frover-link%2Fdemo.rrd"
    )


def test_viewer_url_without_a_base_url_stays_relative(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(site.SiteError):
        site.render_page(Path("/nonexistent"))
    assert site.viewer_url("", "1.2.3") == "https://app.rerun.io/version/1.2.3/?url=demo.rrd"


@pytest.mark.parametrize(
    ("explicit", "env", "remote", "expected", "slug"),
    [
        (BASE_URL, {}, "", BASE_URL, "broiisapro/rover-link"),
        (
            None,
            {"GITHUB_REPOSITORY": "broiisapro/rover-link"},
            "",
            BASE_URL,
            "broiisapro/rover-link",
        ),
        (None, {}, "git@github.com:broiisapro/rover-link.git", BASE_URL, "broiisapro/rover-link"),
        (
            None,
            {},
            "https://github.com/broiisapro/rover-link.git",
            BASE_URL,
            "broiisapro/rover-link",
        ),
        (None, {}, "", "", None),
    ],
)
def test_resolve_base_url(
    explicit: str | None,
    env: dict[str, str],
    remote: str,
    expected: str,
    slug: str | None,
) -> None:
    base, repo = site.resolve_base_url(explicit, env=env, remote=remote)

    assert base == expected
    assert repo == slug


def test_base_url_from_the_environment_beats_the_remote() -> None:
    base, slug = site.resolve_base_url(
        None,
        env={"GITHUB_REPOSITORY": "someone/else"},
        remote="git@github.com:broiisapro/rover-link.git",
    )

    assert (base, slug) == ("https://someone.github.io/else/", "someone/else")


def test_repository_slug_handles_non_github_remotes() -> None:
    assert site.repository_slug("https://gitlab.com/owner/repo.git") is None
    assert site.repository_slug("") is None
    assert site.repository_slug("git@github.com:owner/repo.git") == "owner/repo"


def test_slug_from_base_url() -> None:
    assert site.slug_from_base_url(BASE_URL) == "broiisapro/rover-link"
    assert site.slug_from_base_url("https://example.com/") is None


def test_relative_base_url_warns(
    published: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    site.site(published, tmp_path / "site", base_url=None, env={}, remote="")

    captured = capsys.readouterr()
    assert "WARNING: no pages base URL" in captured.err


def test_html_escapes_table_and_resume_text(published: Path, tmp_path: Path) -> None:
    rows = publish.read_summary(published)
    for row in rows:
        row["condition_id"] = 'a<b>&"c'
    html = site.render_table_html(rows)

    assert "a&lt;b&gt;&amp;&quot;c" in html
    assert "<b>" not in html


def test_table_orders_conditions_from_clean_to_degraded(published: Path) -> None:
    rows = publish.read_summary(published)

    cells = site.table_cells(rows)

    assert [row[0] for row in cells] == [
        "c00_clean_d50",
        "c00_clean_d50",
        "c01_l5_d100",
        "c01_l5_d100",
        "c04_l5_d100_r800",
        "c04_l5_d100_r800",
        "c02_l10_d100_r2000",
        "c02_l10_d100_r2000",
        "c03_l20_d100_r2000",
        "c03_l20_d100_r2000",
        "c05_l40_d300_r1000",
        "c05_l40_d300_r1000",
    ]
    assert cells[2] == [
        "c01_l5_d100",
        "baseline",
        "5",
        "100",
        "none",
        "200.0",
        "125.0",
        "125.0",
        "0.950",
        "0.950",
        "6.7",
    ]


def test_render_is_idempotent(published: Path, tmp_path: Path) -> None:
    out = tmp_path / "site"

    first = render(published, out).index.read_bytes()
    second = render(published, out).index.read_bytes()

    assert first == second


def test_missing_published_dir_fails(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    code = site.main([str(tmp_path / "nope"), "--out", str(tmp_path / "_site")])

    assert code == 1
    assert capsys.readouterr().err.startswith("ERROR: ")


def test_missing_plots_fail(published: Path, tmp_path: Path) -> None:
    copy = tmp_path / "published"
    copy.mkdir()
    for name in ("summary.csv", "meta.json"):
        (copy / name).write_bytes((published / name).read_bytes())

    with pytest.raises(site.SiteError, match="plots/"):
        site.render_page(copy, base_url=BASE_URL)


def test_page_has_no_external_css_or_scripts(published: Path, tmp_path: Path) -> None:
    html = render(published, tmp_path / "site").index.read_text()

    assert "<script" not in html
    assert 'rel="stylesheet"' not in html
    assert "<link" not in html


def test_cli_prints_the_site_summary(
    published: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    code = site.main(
        [
            str(published),
            "--out",
            str(tmp_path / "_site"),
            "--base-url",
            BASE_URL,
        ]
    )

    captured = capsys.readouterr()
    assert code == 0
    assert "SITE: " in captured.out
    assert f"viewer {site.sdk_version()}" in captured.out
    assert "repo broiisapro/rover-link" in captured.out


def edited_copy(published: Path, out: Path, **changes: object) -> Path:
    """Copy a published folder with some meta.json keys changed (None removes one)."""
    shutil.copytree(published, out)
    meta = json.loads((out / "meta.json").read_text()) | changes
    kept = {key: value for key, value in meta.items() if value is not None}
    (out / "meta.json").write_text(json.dumps(kept))
    return out


def test_cli_run_count_comes_from_meta(
    published: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    copy = edited_copy(published, tmp_path / "published", run_count=34)

    code = site.main([str(copy), "--out", str(tmp_path / "_site"), "--base-url", BASE_URL])

    assert code == 0
    assert "(34 runs, " in capsys.readouterr().out


@pytest.mark.parametrize("key", ["run_count", "reps"])
def test_page_needs_the_counts_from_meta(
    published: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str], key: str
) -> None:
    copy = edited_copy(published, tmp_path / "published", **{key: None})

    code = site.main([str(copy), "--out", str(tmp_path / "_site"), "--base-url", BASE_URL])

    assert code == 1
    assert f"meta.json has no {key}" in capsys.readouterr().err


def test_workflow_is_manual_and_deploys_pages() -> None:
    config = yaml.safe_load(WORKFLOW.read_text())
    triggers = config.get("on", config.get(True))

    assert set(triggers) == {"workflow_dispatch"}
    assert config["permissions"]["pages"] == "write"
    assert config["permissions"]["id-token"] == "write"
    for job in ("build", "deploy"):
        assert config["jobs"][job]["runs-on"] == "ubuntu-24.04-arm"
    build = config["jobs"]["build"]["steps"]
    commands = " ".join(step.get("run", "") for step in build if isinstance(step, dict))
    assert "python -m rover_link_harness.site" in commands
    assert "results/published" in commands
    used = [step.get("uses", "") for step in build if isinstance(step, dict)]
    assert any(action.startswith("actions/upload-pages-artifact@") for action in used)
    deploy = config["jobs"]["deploy"]["steps"]
    assert any(step.get("uses", "").startswith("actions/deploy-pages@") for step in deploy)


# --- later phases -----------------------------------------------------------

REPS = (1, 2, 3)
ORIGIN = {
    "git_shas": ["1" * 40],
    "image_ids": ["sha256:1"],
    "backends": ["netem"],
    "seeds": [42],
}
RADIOS = {"radio900": {"loss_pct": 1}, "radio24": {"loss_pct": 5}}
SWEEPS = {
    "failover": {
        "duration_s": 40,
        "conditions": [
            {"id": "outage_clean", "networks": {"radio900": {}, "radio24": {}}},
            {"id": "outage_loss", "networks": RADIOS},
        ],
        "profiles": ["tuned-dual"],
    },
    "fec": {
        "duration_s": 60,
        "conditions": [
            {"id": "l5_d100_r2000", "loss_pct": 5, "delay_ms": 100, "rate_kbit": 2000},
            {"id": "l10_d100_r2000", "loss_pct": 10, "delay_ms": 100, "rate_kbit": 2000},
        ],
        "variants": [
            {"name": name, "profile": "tuned", "params": {"encoder_node": {"fec_enabled": on}}}
            for name, on in (("fec_off", False), ("fec_on", True), ("fec_small", True))
        ],
    },
    "realism": {
        "kind": "realism",
        "duration_s": 120,
        "warmup_s": 5,
        "profiles": ["baseline", "tuned"],
        "traces": ["raca-car-1", {"id": "raca-train-1", "offset_s": 190}],
        "scenarios": ["crater_descent"],
    },
}
CELL = {
    "loss_model": "bernoulli",
    "readback_ok": True,
    "bag_ok": True,
    "contended": False,
    "teleop_p95_ms": 130.0,
}
# What the report shows of each run on a changing link, besides the latency.
MEASURED = {
    "teleop_delivery": 0.98,
    "telemetry_delivery": 0.9756,
    "science_delivery": 1.0,
    "video_stall_pct": float("nan"),
}
REALISM_REPORT = """# Rover Link: traces and scenarios

## Static sweep vs trace-driven

Traces rescaled to 200 to 4000 kbit/s, and the scenarios:

| profile | windows | number | teleop p95 MAPE % (of) | video stall MAPE % (of) |
| --- | --- | --- | --- | --- |
| baseline | all | 6 | 61 (5) | 72 (4) |
| baseline | without an outage | 4 | 31 (4) | 42 (4) |
| tuned | all | 6 | 23 (6) | 34 (5) |
| tuned | without an outage | 4 | 13 (4) | 24 (3) |

![Predicted and measured](plots/static_vs_trace.png)

### Each trace and scenario

| trace_id or scenario | profile | reps | teleop p95 ms | teleop delivery \
| telemetry delivery | science delivery | video stall % |
| --- | --- | --- | --- | --- | --- | --- | --- |
""" + "".join(
    f"| {name} | {profile} | 3 | 130 | 0.980 | 0.976 | 1.000 | – |\n"
    for name in ("raca-car-1", "raca-train-1", "crater_descent")
    for profile in ("baseline", "tuned")
)


def write_csv(path: Path, rows: list[dict], columns: tuple[str, ...] | None = None) -> None:
    pd.DataFrame(rows, columns=columns and list(columns)).to_csv(path, index=False)


def write_sweep(folder: Path, cells: list[tuple[str, str, dict]]) -> None:
    """An analyzed sweep: ``summary.csv`` and ``meta.json``."""
    folder.mkdir()
    rows = [
        CELL | {"condition_id": condition, "profile": profile, "rep": rep} | values
        for condition, profile, values in cells
        for rep in REPS
    ]
    write_csv(folder / "summary.csv", rows, SUMMARY_COLUMNS)
    conditions = {condition for condition, _, _ in cells}
    meta = {"run_count": len(rows), "condition_count": len(conditions), "reps": len(REPS)}
    matrix = next(
        matrix
        for matrix in (Matrix.model_validate(SWEEPS[name]) for name in ("failover", "fec"))
        if conditions <= {condition.id for condition in matrix.conditions}
    )
    meta |= ORIGIN | {"settings": publish.matrix_settings(matrix)}
    (folder / "meta.json").write_text(json.dumps(meta))


def edit_meta(folder: Path, **changes: object) -> None:
    path = folder / "meta.json"
    path.write_text(json.dumps(json.loads(path.read_text()) | changes))


def write_failover(folder: Path) -> None:
    conditions = ("outage_clean", "outage_loss")
    write_sweep(folder, [(condition, "tuned-dual", {}) for condition in conditions])
    rows = [
        {
            "condition_id": condition,
            "profile": "tuned-dual",
            "rep": rep,
            "failover_ms": 1000.0 * number + 100 * rep,
            "recovery_ms": 3000.0 * number + 100 * rep,
            "teleop_p95_before_ms": 41.0,
            "teleop_p95_outage_ms": 43.0,
            "teleop_p95_ratio": 43 / 41,
            "teleop_delivery_outage": 0.987,
            "video_radio24_pct": 98.5,
            "router_restarts": rep - 1,
        }
        for number, condition in enumerate(conditions, 1)
        for rep in REPS
    ]
    write_csv(folder / "summary_phase2.csv", rows, FAILOVER_COLUMNS)


def write_fec(folder: Path) -> None:
    stalls = {"tuned:fec_off": 31.5, "tuned:fec_on": 12.5, "tuned:fec_small": 11.5}
    write_sweep(
        folder,
        [
            (f"l{loss}_d100_r2000", profile, link | {"video_stall_pct": stall + loss})
            for loss in (5, 10)
            for link in ({"loss_pct": loss, "delay_ms": 100, "rate_kbit": 2000},)
            for profile, stall in stalls.items()
        ],
    )


def write_handoff(folder: Path, **changes: object) -> None:
    folder.mkdir()
    result = {
        "name": "autonomy_handoff",
        "passed": True,
        "took_s": 37.3,
        "off_m": 0.42,
        "deadline_s": 60,
        "tolerance_m": 1.0,
        "contended": False,
        "git_sha": "1" * 40,
        "image_ids": {"rover-link:nav": "sha256:1"},
        "line": "SCENARIO PASSED: reached breadcrumb within 1.0 m in 37 s (T <= 60); link restored",
    }
    (folder / "scenario.json").write_text(json.dumps(result | changes))


def write_realism(folder: Path) -> None:
    (folder / "plots").mkdir(parents=True)
    subjects = {"raca-car-1": "car", "raca-train-1": "train", "crater_descent": "scenario"}
    # The sweep over other scaling ranges writes into the same folder.
    names = [*subjects, "raca-car-1_100-2000"]
    cells = [
        CELL
        | MEASURED
        | {"condition_id": name, "profile": profile, "rep": rep, "player_ok": True}
        | {"mobility_mode": subjects.get(name, "car")}
        for name in names
        for profile in ("baseline", "tuned")
        for rep in REPS
    ]
    write_csv(folder / "summary_realism.csv", cells)
    windows = [cell | {"start_ms": start} for cell in cells for start in (0, 10_000)]
    write_csv(folder / "windows_realism.csv", windows)
    (folder / "report.md").write_text(REALISM_REPORT)
    settings = [
        {"condition_id": name, "profile": profile, "warmup_s": 5.0, "duration_s": 120.0}
        for name in names
        for profile in ("baseline", "tuned")
    ]
    meta = ORIGIN | {"backends": ["trace-player"], "settings": settings}
    (folder / "meta.json").write_text(json.dumps(meta))
    (folder / "plots" / "static_vs_trace.png").write_bytes(b"made-up plot")


PHASES: dict[str, tuple[str, Callable[[Path], None]]] = {
    "published-failover": ("Dual radio and failover", write_failover),
    "published-fec": ("Video error correction", write_fec),
    "published-handoff": ("Autonomy handoff", write_handoff),
    "published-realism": ("Realism", write_realism),
}


@pytest.fixture()
def results(published: Path, tmp_path: Path) -> Path:
    """A results folder of its own, so that a test can put more folders beside published."""
    shutil.copytree(published, tmp_path / "results" / "published")
    sweeps = tmp_path / "sweeps"
    sweeps.mkdir()
    for name, matrix in SWEEPS.items():
        (sweeps / f"{name}.yaml").write_text(yaml.safe_dump(matrix))
    return tmp_path / "results"


def render_phases(results: Path) -> str:
    out = results.parent / "_site"
    return render(
        results / "published", out, sweeps_dir=results.parent / "sweeps"
    ).index.read_text()


def headings(page: str) -> list[str]:
    return re.findall(r"<h2>(.*?)</h2>", page)


def section(page: str, title: str) -> str:
    return page.split(f"<h2>{title}</h2>")[1].split("</section>")[0]


def table(part: str) -> list[list[str]]:
    rows = part.split("<tbody>")[1].split("</tbody>")[0].split("<tr>")[1:]
    return [re.findall(r"<td>(.*?)</td>", row) for row in rows]


def edit_csv(path: Path, change: Callable[[pd.DataFrame], pd.DataFrame]) -> None:
    change(pd.read_csv(path)).to_csv(path, index=False)


def test_without_later_results_the_page_has_only_the_first_phase(
    results: Path, tmp_path: Path
) -> None:
    page = render_phases(results)

    assert headings(page) == ["Dashboard recording", "Results", "Plots"]
    assert "<section" not in page
    assert "  </div>\n\n  <footer>" in page
    assert not (tmp_path / "_site" / "plots" / "static_vs_trace.png").exists()


@pytest.mark.parametrize("name", PHASES)
def test_each_phase_adds_its_own_section_and_changes_nothing_else(results: Path, name: str) -> None:
    title, write = PHASES[name]
    before = render_phases(results)
    write(results / name)

    page = render_phases(results)

    assert headings(page) == ["Dashboard recording", "Results", "Plots", title]
    assert re.sub(r"\n  <section>.*</section>\n", "", page, flags=re.DOTALL) == before


def test_all_phases_appear_in_order_before_the_footer(results: Path) -> None:
    for name, (_, write) in PHASES.items():
        write(results / name)

    page = render_phases(results)

    assert headings(page)[3:] == [title for title, _ in PHASES.values()]
    assert page.rindex("</section>") < page.index("<footer>")
    assert page.count("<section>") == page.count("</section>") == 4


def test_failover_shows_the_median_and_the_slowest_switch(results: Path) -> None:
    write_failover(results / "published-failover")

    part = section(render_phases(results), "Dual radio and failover")

    switching = [["1200", "1300", "3200", "3300"], ["2200", "2300", "6200", "6300"]]
    rest = ["41.0", "43.0", "0.987", "98.5", "3"]
    assert table(part) == [
        ["outage_clean", "tuned-dual", "0", "0", *switching[0], *rest],
        ["outage_loss", "tuned-dual", "1", "5", *switching[1], *rest],
    ]
    assert "3 repetitions" in part


def test_a_picture_that_never_came_is_shown_as_nan(results: Path) -> None:
    folder = results / "published-failover"
    write_failover(folder)
    late = {"failover_ms": float("nan")}
    edit_csv(folder / "summary_phase2.csv", lambda rows: rows.assign(**late))

    part = section(render_phases(results), "Dual radio and failover")

    assert [row[4:6] for row in table(part)] == [["nan", "nan"], ["nan", "nan"]]


def test_error_correction_shows_every_variant_by_condition(results: Path) -> None:
    write_fec(results / "published-fec")

    part = section(render_phases(results), "Video error correction")

    assert [(row[0], row[1], row[-1]) for row in table(part)] == [
        ("l5_d100_r2000", "tuned:fec_off", "36.5"),
        ("l5_d100_r2000", "tuned:fec_on", "17.5"),
        ("l5_d100_r2000", "tuned:fec_small", "16.5"),
        ("l10_d100_r2000", "tuned:fec_off", "41.5"),
        ("l10_d100_r2000", "tuned:fec_on", "22.5"),
        ("l10_d100_r2000", "tuned:fec_small", "21.5"),
    ]
    assert "smaller picture" in part


def test_handoff_shows_the_printed_line_and_the_measurements(results: Path) -> None:
    write_handoff(results / "published-handoff")

    part = section(render_phases(results), "Autonomy handoff")

    assert "in 37 s (T &lt;= 60); link restored" in part
    assert [row[1:] for row in table(part)] == [["37.3 s", "60 s"], ["0.42 m", "1 m"]]


def test_a_failed_handoff_is_shown_as_failed(results: Path) -> None:
    line = "SCENARIO FAILED: no return within 60 s"
    write_handoff(results / "published-handoff", passed=False, took_s=None, off_m=None, line=line)

    part = section(render_phases(results), "Autonomy handoff")

    assert line in part
    assert [row[1] for row in table(part)] == ["–", "–"]


def test_realism_shows_the_plot_and_the_errors_from_the_report(results: Path) -> None:
    write_realism(results / "published-realism")

    page = render_phases(results)
    part = section(page, "Realism")

    assert 'src="plots/static_vs_trace.png"' in part
    copied = results.parent / "_site" / "plots" / "static_vs_trace.png"
    assert copied.read_bytes() == b"made-up plot"
    assert table(part) == [
        ["baseline", "all", "6", "61 (5)", "72 (4)"],
        ["baseline", "without an outage", "4", "31 (4)", "42 (4)"],
        ["tuned", "all", "6", "23 (6)", "34 (5)"],
        ["tuned", "without an outage", "4", "13 (4)", "24 (3)"],
    ]
    assert "2 recorded traces and 1 scenario" in part
    assert "public LTE mobility traces, rescaled" in part
    assert "Raca" in part and "creativecommons.org/licenses/by/4.0" in part


def drop_last_row(path: Path) -> None:
    edit_csv(path, lambda rows: rows.iloc[:-1])


def set_first(path: Path, column: str, value: object) -> None:
    def change(rows: pd.DataFrame) -> pd.DataFrame:
        rows[column] = [value, *rows[column][1:]]
        return rows

    edit_csv(path, change)


def replace_text(path: Path, old: str, new: str) -> None:
    text = path.read_text()
    assert old in text
    path.write_text(text.replace(old, new))


FAILOVER, FEC, HANDOFF, REALISM = PHASES
BROKEN: dict[str, tuple[str, Callable[[Path], object], str]] = {
    "failover: contended": (
        FAILOVER,
        lambda d: set_first(d / "summary.csv", "contended", True),
        "contended is not False in 1 run: outage_clean/tuned-dual#1",
    ),
    "failover: unconfirmed link settings": (
        FAILOVER,
        lambda d: set_first(d / "summary.csv", "readback_ok", False),
        "readback_ok is not True",
    ),
    "failover: no table about the outage": (
        FAILOVER,
        lambda d: (d / "summary_phase2.csv").unlink(),
        "missing summary_phase2.csv",
    ),
    "failover: the two tables disagree": (
        FAILOVER,
        lambda d: drop_last_row(d / "summary_phase2.csv"),
        "summary_phase2.csv and summary.csv are not about the same runs",
    ),
    "failover: a column is missing": (
        FAILOVER,
        lambda d: edit_csv(d / "summary_phase2.csv", lambda r: r.drop(columns="recovery_ms")),
        "summary_phase2.csv has no recovery_ms",
    ),
    "fec: empty table": (
        FEC,
        lambda d: edit_csv(d / "summary.csv", lambda rows: rows.iloc[:0]),
        "summary.csv has no rows",
    ),
    "fec: empty file": (FEC, lambda d: (d / "summary.csv").write_text(""), "No columns"),
    "fec: one condition not measured": (
        FEC,
        lambda d: edit_csv(d / "summary.csv", lambda r: r[r.condition_id != "l10_d100_r2000"]),
        "3 matrix cells are missing",
    ),
    "fec: one run missing": (
        FEC,
        lambda d: drop_last_row(d / "summary.csv"),
        "meta.json says 18 runs, summary.csv has 17 rows",
    ),
    "fec: no counts": (
        FEC,
        lambda d: (d / "meta.json").write_text("{}"),
        "meta.json has no run_count",
    ),
    "handoff: not JSON": (
        HANDOFF,
        lambda d: (d / "scenario.json").write_text("{"),
        "scenario.json is not a JSON object",
    ),
    "handoff: another scenario": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", "autonomy_handoff", "other"),
        "scenario.json is about 'other'",
    ),
    "handoff: passed without a time": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", "37.3", "null"),
        "scenario.json has no number for took_s",
    ),
    "handoff: passed after the deadline": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", "37.3", "61.5"),
        "scenario.json says passed, but took_s is over deadline_s",
    ),
    "handoff: the line says something else": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", "SCENARIO PASSED", "SCENARIO FAILED"),
        "the line in scenario.json does not start with 'SCENARIO PASSED: '",
    ),
    "handoff: contended": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", '"contended": false', '"contended": true'),
        "does not say that the machine was idle",
    ),
    "handoff: nothing about the machine": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", '"contended": false, ', ""),
        "does not say that the machine was idle",
    ),
    "handoff: no commit": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", "1" * 40, "unknown"),
        "scenario.json does not say which commit and images it was measured with",
    ),
    "handoff: an image is not known": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", "sha256:1", "unknown"),
        "scenario.json does not say which commit and images it was measured with",
    ),
    "handoff: no images": (
        HANDOFF,
        lambda d: replace_text(d / "scenario.json", '{"rover-link:nav": "sha256:1"}', "{}"),
        "scenario.json does not say which commit and images it was measured with",
    ),
    "realism: from two commits": (
        REALISM,
        lambda d: edit_meta(d, git_shas=["1" * 40, "2" * 40]),
        "measured from 2 commits",
    ),
    "realism: from two images": (
        REALISM,
        lambda d: edit_meta(d, image_ids=["sha256:1", "sha256:2"]),
        "measured with 2 images",
    ),
    "realism: nothing about where it comes from": (
        REALISM,
        lambda d: (d / "meta.json").write_text("{}"),
        "meta.json does not say which commit the cells were measured with",
    ),
    "realism: shorter runs than planned": (
        REALISM,
        lambda d: replace_text(d / "meta.json", '"duration_s": 120.0', '"duration_s": 3.0'),
        "6 cells were not measured as the matrix says: crater_descent/baseline (duration_s)",
    ),
    "realism: contended": (
        REALISM,
        lambda d: set_first(d / "summary_realism.csv", "contended", True),
        "contended is not False",
    ),
    "realism: a player was late": (
        REALISM,
        lambda d: set_first(d / "summary_realism.csv", "player_ok", False),
        "player_ok is not True",
    ),
    "realism: a trace is missing": (
        REALISM,
        lambda d: edit_csv(
            d / "summary_realism.csv", lambda rows: rows[rows.condition_id != "raca-train-1"]
        ),
        "raca-train-1/baseline=0",
    ),
    "realism: too few repetitions": (
        REALISM,
        lambda d: edit_csv(d / "summary_realism.csv", lambda rows: rows[rows.rep < 3]),
        "needs 3 or more repetitions",
    ),
    "realism: no plot": (
        REALISM,
        lambda d: (d / "plots" / "static_vs_trace.png").unlink(),
        "missing plots/static_vs_trace.png",
    ),
    "realism: the report has no comparison": (
        REALISM,
        lambda d: (d / "report.md").write_text("# Rover Link — sweep report\n"),
        "report.md has no comparison with a static sweep",
    ),
    "realism: the report leaves out a profile": (
        REALISM,
        lambda d: replace_text(d / "report.md", "| tuned |", "| other |"),
        "report.md has no error for tuned",
    ),
    "realism: the report is older than the results": (
        REALISM,
        lambda d: replace_text(d / "report.md", "| all | 6 |", "| all | 9 |"),
        "report.md counts 9 windows for baseline, windows_realism.csv has 6",
    ),
    "realism: measured again, with as many windows as before": (
        REALISM,
        lambda d: edit_csv(d / "summary_realism.csv", lambda r: r.assign(teleop_p95_ms=140.0)),
        "report.md is not about these results: teleop p95 ms of raca-car-1/baseline is 130 "
        "there and 140 in summary_realism.csv",
    ),
    "realism: measured again, and the video did stall this time": (
        REALISM,
        lambda d: edit_csv(d / "summary_realism.csv", lambda r: r.assign(video_stall_pct=2.5)),
        "video stall % of raca-car-1/baseline is – there and 2.5 in summary_realism.csv",
    ),
    "realism: measured again with more repetitions": (
        REALISM,
        lambda d: edit_csv(
            d / "summary_realism.csv", lambda r: pd.concat([r, r[r.rep == 1].assign(rep=4)])
        ),
        "reps of raca-car-1/baseline is 3 there and 4 in summary_realism.csv",
    ),
    "realism: the report leaves out a trace": (
        REALISM,
        lambda d: replace_text(d / "report.md", "| raca-train-1 | tuned |", "| other | tuned |"),
        "report.md has no results of raca-train-1/tuned",
    ),
    "realism: a report about spoiled runs, although the results are clean": (
        REALISM,
        lambda d: replace_text(
            d / "report.md", "\n## Static", "\n**Do not quote these numbers.** 1 runs\n\n## Static"
        ),
        "report.md says that its numbers must not be quoted",
    ),
}


@pytest.mark.parametrize(("name", "damage", "message"), BROKEN.values(), ids=BROKEN)
def test_broken_later_results_are_an_error_and_write_no_page(
    results: Path, tmp_path: Path, name: str, damage: Callable[[Path], object], message: str
) -> None:
    PHASES[name][1](results / name)
    damage(results / name)

    with pytest.raises(site.SiteError) as error:
        render_phases(results)

    assert name in str(error.value)
    assert message in str(error.value)
    assert not (tmp_path / "_site").exists()


@pytest.mark.parametrize("name", PHASES)
def test_an_empty_folder_of_a_later_phase_is_an_error(
    results: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str], name: str
) -> None:
    (results / name).mkdir()

    code = site.main([str(results / "published"), "--out", str(tmp_path / "_site")])

    error = capsys.readouterr().err
    assert code == 1
    assert error.startswith("ERROR: ") and f"{name}: missing " in error


# ------------------------------------------------ publishing the later phases


def publish_later(results: Path, source: Path, name: str) -> publish.PublishResult:
    return publish.publish_later(source, results / name, sweeps_dir=results.parent / "sweeps")


@pytest.mark.parametrize("name", PHASES)
def test_a_published_later_phase_is_what_its_section_needs(
    results: Path, tmp_path: Path, name: str
) -> None:
    title, write = PHASES[name]
    source = tmp_path / "measured"
    write(source)
    (source / "cells").mkdir()
    (source / "cells" / "raw.jsonl").write_text("too big to publish")
    if not (source / "report.md").exists():
        (source / "report.md").write_text("every run")

    result = publish_later(results, source, name)

    assert headings(render_phases(results)).count(title) == 1
    copied = {str(p.relative_to(result.out_dir)) for p in result.out_dir.rglob("*") if p.is_file()}
    assert copied == set(result.files) and "report.md" in copied
    assert "cells/raw.jsonl" not in copied


@pytest.mark.parametrize(("name", "damage", "message"), BROKEN.values(), ids=BROKEN)
def test_broken_later_results_are_not_published(
    results: Path, tmp_path: Path, name: str, damage: Callable[[Path], object], message: str
) -> None:
    source = tmp_path / "measured"
    PHASES[name][1](source)
    damage(source)

    with pytest.raises(publish.PublishError) as error:
        publish_later(results, source, name)

    assert "refusing to publish" in str(error.value) and message in str(error.value)
    assert not (results / name).exists()


def test_the_realism_report_can_be_made_again_from_the_published_copy(
    results: Path, tmp_path: Path
) -> None:
    """``report --compare`` reads these, and nothing else of the sweep."""
    write_realism(tmp_path / "measured")
    result = publish_later(results, tmp_path / "measured", REALISM)
    assert {"meta.json", "summary_realism.csv", "windows_realism.csv"} <= set(result.files)


def test_an_older_report_does_not_stay_behind(results: Path, tmp_path: Path) -> None:
    source = tmp_path / "measured"
    write_fec(source)
    write_fec(results / FEC)
    (results / FEC / "report.md").write_text("from an older sweep")

    publish_later(results, source, FEC)

    assert not (results / FEC / "report.md").exists()


def test_a_later_phase_needs_the_folder_that_the_page_reads(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    write_handoff(tmp_path / "measured")
    code = publish.main(["later", str(tmp_path / "measured"), str(tmp_path / "published-hand")])

    assert code == 1
    assert "published-handoff" in capsys.readouterr().err
    assert not (tmp_path / "published-hand").exists()


def test_the_handoff_is_published_from_the_command_line(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    write_handoff(tmp_path / "measured")
    out = tmp_path / HANDOFF

    assert publish.main(["later", str(tmp_path / "measured"), str(out)]) == 0
    assert capsys.readouterr().out == f"PUBLISHED: 1 files -> {out}\n"
