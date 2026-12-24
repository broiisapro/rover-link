"""The static GitHub Pages demo page (ship plan item 3).

Everything is rendered from a published results directory with no network: the
fixture is the deterministic quick-sweep tree, analyzed and published first so
the page sees the same files the real site would. The workflow test parses the
YAML instead of running it.
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml
from rover_link_harness import analysis, publish, site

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
