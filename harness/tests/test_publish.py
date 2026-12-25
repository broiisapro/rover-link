"""Publishing a sweep and rendering the README results block.

The fixture is the deterministic quick-sweep tree that the other analysis
tests use, analyzed into a real ``summary.csv``; the publication rules and the
block renderer are pure functions on top of it.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pandas as pd
import pytest
from rover_link_harness import analysis, publish
from rover_link_harness.report import render_resume_line
from rover_link_harness.sweep import HostStatsCollector, RealClock, Variant, load_matrix

FIXTURES = Path(__file__).resolve().parent / "fixtures"
GENERATOR = FIXTURES / "quick_sweep" / "make_quick_sweep.py"
REPO_ROOT = Path(__file__).resolve().parents[2]
QUICK_MATRIX = REPO_ROOT / "configs" / "sweeps" / "quick.yaml"
FULL_MATRIX = REPO_ROOT / "configs" / "sweeps" / "full.yaml"
# Of the sweep that GENERATOR writes.
SAMPLE_WARMUP_S, SAMPLE_DURATION_S = 2.0, 10
GATES = REPO_ROOT / "configs" / "gates" / "phase1.yaml"

BYPASS = {
    "blackout_delivered": 0,
    "failsafe_ms": 520.0,
    "rearm_ms": 1500.0,
    "t_blackout_start_ns": 1_700_000_100_000_000_000,
    "t_blackout_end_ns": 1_700_000_105_000_000_000,
    "passed": True,
    "git_sha": "1" * 40,
    "image_id": "sha256:" + "1" * 64,
    "load_avg_max": 2.5,
}
# Where a set comes from, as ``analyze`` writes it. The same as in BYPASS.
ORIGIN = {
    "git_shas": ["1" * 40],
    "image_ids": ["sha256:" + "1" * 64],
    "backends": ["netem"],
    "seeds": [42],
}

EXPECTED_RESUME_LINE = (
    "Rover Link — teleop p95 250 ms at 20% loss (stock 500 ms); "
    "video stalls cut 70% under an 800 kbit/s cap; failsafe 520 ms"
)


def build_tree(directory: Path, *, bypass: bool = True) -> Path:
    subprocess.run(
        [sys.executable, str(GENERATOR), "--out", str(directory)],
        check=True,
        capture_output=True,
    )
    if bypass:
        (directory / publish.BYPASS_FILE).write_text(json.dumps(BYPASS))
    assert analysis.main(directory=str(directory)) == 0
    return directory


@pytest.fixture(scope="module")
def sweep_tree(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return build_tree(tmp_path_factory.mktemp("publish-sweep"))


def matrix_rows(matrix, *, reps: int = 3, contended: int = 0) -> list[dict]:
    rows = []
    for condition in matrix.conditions:
        for profile in matrix.profiles:
            for rep in range(1, reps + 1):
                index = len(rows)
                rows.append(
                    {
                        "condition_id": condition.id,
                        "profile": profile,
                        "rep": rep,
                        "contended": index < contended,
                        "readback_ok": True,
                        "bag_ok": True,
                    }
                )
    return rows


def full_meta(matrix, *, reps: int = 3) -> dict:
    return {
        "reps": reps,
        "condition_count": len(matrix.conditions),
        "run_count": len(matrix.conditions) * len(matrix.profiles) * reps,
        "settings": publish.matrix_settings(matrix),
    } | ORIGIN


def test_check_publication_accepts_a_complete_three_rep_matrix() -> None:
    matrix = load_matrix(QUICK_MATRIX)

    problems = publish.check_publication(matrix_rows(matrix), full_meta(matrix), matrix)

    assert problems == []


def test_check_publication_refuses_contended_rows() -> None:
    matrix = load_matrix(QUICK_MATRIX)

    problems = publish.check_publication(
        matrix_rows(matrix, contended=2), full_meta(matrix), matrix
    )

    assert len(problems) == 1
    assert "2 contended cells" in problems[0]


def test_a_cell_whose_load_could_not_be_read_is_not_published(tmp_path, monkeypatch) -> None:
    monkeypatch.setattr("rover_link_harness.sweep.read_load", lambda compose: None)
    compose = SimpleNamespace(
        compose_output=lambda *args: subprocess.CompletedProcess(args, returncode=1)
    )
    collector = HostStatsCollector(compose=compose, clock=RealClock())
    collector.sample_once()
    tree = build_tree(tmp_path / "sweep")
    cell = tree / "c00_clean_d50" / "baseline" / "rep01"
    (cell / "host_stats.json").write_text(json.dumps(collector.finish(0, 1)))

    assert problems_of(tree) == [
        "1 contended cells (load average over 8, or not known, while they ran): "
        "c00_clean_d50/baseline#1"
    ]


@pytest.mark.parametrize(
    ("column", "says"),
    [
        ("readback_ok", "1 cells whose link was not impaired as asked: c00_clean_d50/baseline#1"),
        ("bag_ok", "1 cells without a complete recording: c00_clean_d50/baseline#1"),
    ],
)
def test_check_publication_refuses_a_cell_that_was_not_measured_properly(column, says) -> None:
    matrix = load_matrix(QUICK_MATRIX)
    rows = matrix_rows(matrix)
    rows[0][column] = "False"  # as csv.DictReader gives it

    problems = publish.check_publication(rows, full_meta(matrix), matrix)

    assert problems == [says]


@pytest.mark.parametrize(
    ("key", "values", "says"),
    [
        ("git_shas", ["aaa", "bbb"], "measured from 2 commits: aaa, bbb"),
        ("backends", ["netem", "other"], "measured with 2 backends: netem, other"),
        ("image_ids", ["sha256:1", "sha256:2"], "measured with 2 images: sha256:1, sha256:2"),
        ("seeds", [42, 7], "measured with 2 seeds: 42, 7"),
    ],
)
def test_check_publication_refuses_a_mixed_set(key, values, says) -> None:
    matrix = load_matrix(QUICK_MATRIX)
    meta = full_meta(matrix)

    assert publish.check_publication(matrix_rows(matrix), meta | {key: values[:1]}, matrix) == []
    assert publish.check_publication(matrix_rows(matrix), meta | {key: values}, matrix) == [says]


@pytest.mark.parametrize("values", [None, [], ["unknown"]])
@pytest.mark.parametrize(
    ("key", "what"),
    [("git_shas", "commit"), ("image_ids", "image"), ("backends", "backend"), ("seeds", "seed")],
)
def test_check_publication_refuses_a_set_of_unknown_origin(key, what, values) -> None:
    matrix = load_matrix(QUICK_MATRIX)
    meta = full_meta(matrix) | {key: values}

    assert publish.check_publication(matrix_rows(matrix), meta, matrix) == [
        f"meta.json does not say which {what} the cells were measured with"
    ]


@pytest.mark.parametrize("value", [None, float("nan"), "", "unknown"])
@pytest.mark.parametrize("column", ["contended", "readback_ok", "bag_ok"])
def test_check_publication_refuses_a_cell_that_does_not_say_it_is_good(column, value) -> None:
    matrix = load_matrix(QUICK_MATRIX)
    rows = matrix_rows(matrix)
    rows[0][column] = value

    problems = publish.check_publication(rows, full_meta(matrix), matrix)

    assert len(problems) == 1
    assert problems[0].endswith(": c00_clean_d50/baseline#1")


def edit_condition(cell: Path, **changes) -> None:
    path = cell / "condition.json"
    path.write_text(json.dumps(json.loads(path.read_text()) | changes))


def problems_of(tree: Path) -> list[str]:
    """What is wrong with a sweep of the quick matrix, besides that it ran only once."""
    meta = analysis.analyze(tree)["meta"]
    rows = pd.read_csv(tree / "summary.csv").to_dict("records")
    # The sample is shorter than a real sweep: see make_quick_sweep.py.
    times = {"warmup_s": SAMPLE_WARMUP_S, "duration_s": SAMPLE_DURATION_S}
    matrix = load_matrix(QUICK_MATRIX).model_copy(update=times)
    problems = publish.check_publication(rows, meta, matrix)
    return [line for line in problems if not line.startswith("only 1 repetition")]


def test_the_cells_must_have_been_measured_as_the_matrix_says(tmp_path: Path) -> None:
    tree = build_tree(tmp_path / "sweep")
    assert problems_of(tree) == []

    cell = tree / "c03_l20_d100_r2000" / "tuned" / "rep01"
    params = json.loads((cell / "condition.json").read_text())["params"]
    edit_condition(cell, params=params | {"loss_pct": 1})
    short = tree / "c00_clean_d50" / "baseline" / "rep01"
    began = json.loads((short / "condition.json").read_text())["t_warm_ns"]
    edit_condition(short, t_end_ns=began + 3_000_000_000)

    # The readback problem is there too, because only the asked loss was changed here.
    _, line = problems_of(tree)
    assert line.startswith("2 cells were not measured as the matrix says: ")
    assert "c00_clean_d50/baseline (duration_s)" in line
    assert "c03_l20_d100_r2000/tuned (params)" in line


def test_a_set_without_the_settings_of_its_cells_is_not_published() -> None:
    matrix = load_matrix(QUICK_MATRIX)
    meta = full_meta(matrix)

    for settings in (None, [], meta["settings"][1:]):
        problems = publish.check_publication(
            matrix_rows(matrix), meta | {"settings": settings}, matrix
        )
        assert len(problems) == 1
        assert "meta.json does not have the settings of" in problems[0]


def test_an_image_built_half_way_through_a_sweep_is_noticed(tmp_path: Path) -> None:
    tree = build_tree(tmp_path / "sweep")
    edit_condition(
        tree / "c00_clean_d50" / "tuned" / "rep01", image_id="sha256:" + "2" * 64, seed=7
    )

    images = f"sha256:{'1' * 64}, sha256:{'2' * 64}"
    assert problems_of(tree) == [
        f"measured with 2 images: {images}",
        "measured with 2 seeds: 7, 42",
    ]


@pytest.mark.parametrize(
    ("changes", "says"),
    [
        ({"passed": False, "blackout_delivered": 37}, "did not pass"),
        ({"passed": None}, "did not pass"),
        ({"load_avg_max": 91.0}, "ran on a busy machine (load 91.0)"),
        ({"load_avg_max": None}, "does not say how busy the machine was"),
        ({"git_sha": "2" * 40}, "is from another commit than the cells"),
        ({"git_sha": None}, "is from another commit than the cells"),
        ({"image_id": "sha256:2"}, "is from another image than the cells"),
    ],
)
def test_a_blackout_check_that_does_not_belong_to_the_set_is_refused(changes, says) -> None:
    assert publish.check_bypass(BYPASS, ORIGIN) == []
    assert publish.check_bypass(BYPASS | changes, ORIGIN) == [f"bypass.json {says}"]


def test_publish_refuses_a_failed_blackout_check(tmp_path: Path) -> None:
    source = build_tree(tmp_path / "sweep")
    failed = BYPASS | {"passed": False, "blackout_delivered": 37, "failsafe_ms": 140.0}
    (source / publish.BYPASS_FILE).write_text(json.dumps(failed))

    with pytest.raises(publish.PublishError, match=r"bypass\.json did not pass"):
        publish.publish(source, tmp_path / "out", matrix_path=QUICK_MATRIX, repo_root=REPO_ROOT)
    with pytest.raises(ValueError, match="failed blackout check"):
        render_resume_line(publish.read_summary(source), publish.read_bypass(source))


def test_check_publication_refuses_a_missing_cell() -> None:
    matrix = load_matrix(QUICK_MATRIX)
    rows = [row for row in matrix_rows(matrix) if row["condition_id"] != "c02_l10_d100_r2000"]

    problems = publish.check_publication(rows, full_meta(matrix), matrix)

    assert any("2 matrix cells are missing" in problem for problem in problems)


def test_check_publication_refuses_a_cell_outside_the_matrix() -> None:
    matrix = load_matrix(QUICK_MATRIX)
    rows = matrix_rows(matrix) + [
        matrix_rows(matrix)[0] | {"condition_id": "extra", "profile": "tuned"}
    ]

    problems = publish.check_publication(rows, full_meta(matrix), matrix)

    assert any("1 cells are not in the matrix" in problem for problem in problems)


def test_check_publication_refuses_uneven_repetitions() -> None:
    matrix = load_matrix(QUICK_MATRIX)
    rows = matrix_rows(matrix)[:-1]

    problems = publish.check_publication(rows, full_meta(matrix), matrix)

    assert any("cell counts differ" in problem for problem in problems)


def test_check_publication_refuses_a_single_repetition() -> None:
    matrix = load_matrix(QUICK_MATRIX)

    problems = publish.check_publication(
        matrix_rows(matrix, reps=1), full_meta(matrix, reps=1), matrix
    )

    assert any("needs 3" in problem for problem in problems)


def test_check_publication_refuses_a_condition_count_mismatch() -> None:
    matrix = load_matrix(QUICK_MATRIX)

    problems = publish.check_publication(
        matrix_rows(matrix), {"reps": 3, "condition_count": 2}, matrix
    )

    assert any("conditions" in problem for problem in problems)


def test_check_publication_refuses_a_run_count_that_is_not_the_number_of_rows() -> None:
    matrix = load_matrix(QUICK_MATRIX)
    meta = full_meta(matrix) | {"run_count": 12}

    problems = publish.check_publication(matrix_rows(matrix), meta, matrix)

    assert problems == ["meta.json says 12 runs, summary.csv has 36 rows"]


@pytest.mark.parametrize("key", ["run_count", "condition_count", "reps"])
def test_check_publication_refuses_a_meta_file_without_a_count(key: str) -> None:
    matrix = load_matrix(QUICK_MATRIX)
    meta = full_meta(matrix)
    del meta[key]

    problems = publish.check_publication(matrix_rows(matrix), meta, matrix)

    assert problems == [f"meta.json has no {key}"]


def variant_rows(matrix, *, reps: int = 3, contended: bool = False) -> list[dict]:
    """Rows of a variant of the tuned profile that ran on one matrix condition."""
    return [
        {
            "condition_id": matrix.conditions[0].id,
            "profile": "tuned:no_fec",
            "rep": rep,
            "contended": contended,
            "readback_ok": True,
            "bag_ok": True,
        }
        for rep in range(1, reps + 1)
    ]


def with_variant(matrix):
    """The matrix cut to one condition, with the variant of ``variant_rows`` planned."""
    variant = Variant(
        name="no_fec", profile="tuned", params={"encoder_node": {"fec_enabled": False}}
    )
    return matrix.model_copy(update={"conditions": matrix.conditions[:1], "variants": [variant]})


def test_check_publication_accepts_the_variants_of_the_matrix() -> None:
    matrix = with_variant(load_matrix(QUICK_MATRIX))
    rows = matrix_rows(matrix) + variant_rows(matrix)

    problems = publish.check_publication(rows, full_meta(matrix) | {"run_count": len(rows)}, matrix)

    assert problems == []


def test_check_publication_refuses_a_variant_that_is_missing_or_not_planned() -> None:
    plain = load_matrix(QUICK_MATRIX)
    planned = with_variant(plain)
    rows = matrix_rows(planned)
    meta = full_meta(planned) | {"run_count": len(rows)}
    assert publish.check_publication(rows, meta, planned) == [
        "1 matrix cells are missing: c00_clean_d50/tuned:no_fec"
    ]

    rows = matrix_rows(plain) + variant_rows(plain)
    meta = full_meta(plain) | {"run_count": len(rows)}
    assert publish.check_publication(rows, meta, plain) == [
        "1 cells are not in the matrix: c00_clean_d50/tuned:no_fec"
    ]


def test_check_publication_holds_variants_to_the_same_rules() -> None:
    matrix = with_variant(load_matrix(QUICK_MATRIX))
    rows = matrix_rows(matrix) + variant_rows(matrix, reps=2, contended=True)

    problems = publish.check_publication(rows, full_meta(matrix) | {"run_count": len(rows)}, matrix)

    assert len(problems) == 2
    assert "2 contended cells" in problems[0]
    assert "c00_clean_d50/tuned:no_fec=2" in problems[1]


def test_a_variant_does_not_stand_in_for_a_missing_tuned_cell() -> None:
    matrix = with_variant(load_matrix(QUICK_MATRIX))
    first = matrix.conditions[0].id
    rows = [
        row
        for row in matrix_rows(matrix)
        if (row["condition_id"], row["profile"]) != (first, "tuned")
    ] + variant_rows(matrix)

    problems = publish.check_publication(rows, full_meta(matrix), matrix)

    assert problems == [f"1 matrix cells are missing: {first}/tuned"]


def test_allow_partial_skips_every_check() -> None:
    matrix = load_matrix(FULL_MATRIX)
    rows = matrix_rows(matrix, reps=1, contended=4)

    problems = publish.check_publication(
        rows, {"reps": 1, "condition_count": 1}, matrix, allow_partial=True
    )

    assert problems == []


def test_publish_copies_the_artifacts_and_the_plots(sweep_tree: Path, tmp_path: Path) -> None:
    out = tmp_path / "published"

    result = publish.publish(
        sweep_tree, out, matrix_path=QUICK_MATRIX, allow_partial=True, repo_root=REPO_ROOT
    )

    assert result.rows == 12
    assert result.out_dir == out
    for name in ("summary.csv", "report.md", "bypass.json"):
        assert (out / name).read_bytes() == (sweep_tree / name).read_bytes()
    for name in publish.PLOT_FILES:
        assert (out / "plots" / name).read_bytes() == (sweep_tree / "plots" / name).read_bytes()
    assert set(result.files) == {
        "summary.csv",
        "report.md",
        "meta.json",
        "bypass.json",
        *(f"plots/{name}" for name in publish.PLOT_FILES),
    }


def test_a_set_published_in_spite_of_problems_says_so(sweep_tree: Path, tmp_path: Path) -> None:
    out = tmp_path / "published"
    publish.publish(
        sweep_tree, out, matrix_path=QUICK_MATRIX, allow_partial=True, repo_root=REPO_ROOT
    )

    problems = publish.read_meta(out)["unfit"]
    assert any(line.startswith("only 1 repetition") for line in problems)
    block = publish.render_block(out, gates_path=GATES)
    assert "**Work in progress, not a result.** Median over 1 repetition" in block
    assert "unfit" not in publish.read_meta(sweep_tree)


def test_publish_removes_a_stale_bypass_file(tmp_path: Path) -> None:
    source = build_tree(tmp_path / "sweep", bypass=False)
    out = tmp_path / "published"
    out.mkdir()
    (out / publish.BYPASS_FILE).write_text(json.dumps({"failsafe_ms": 1.0}))

    publish.publish(source, out, matrix_path=QUICK_MATRIX, allow_partial=True, repo_root=REPO_ROOT)

    assert not (out / publish.BYPASS_FILE).exists()


def test_publish_refuses_a_partial_set_of_the_full_matrix(sweep_tree: Path, tmp_path: Path) -> None:
    with pytest.raises(publish.PublishError, match="refusing to publish"):
        publish.publish(sweep_tree, tmp_path / "out", matrix_path=FULL_MATRIX, repo_root=REPO_ROOT)


def test_publish_refuses_a_directory_without_plots(tmp_path: Path) -> None:
    source = build_tree(tmp_path / "sweep")
    for plot in (source / "plots").glob("*.png"):
        plot.unlink()

    with pytest.raises(publish.PublishError, match="missing plots/"):
        publish.publish(source, tmp_path / "out", matrix_path=QUICK_MATRIX)


def test_render_block_starts_with_the_exact_resume_line(sweep_tree: Path) -> None:
    block = publish.render_block(sweep_tree, gates_path=GATES)

    first_line = block.splitlines()[0]
    assert first_line == EXPECTED_RESUME_LINE
    assert first_line == render_resume_line(
        publish.read_summary(sweep_tree), publish.read_bypass(sweep_tree)
    )


def test_render_block_table_orders_conditions_from_clean_to_degraded(sweep_tree: Path) -> None:
    block = publish.render_block(sweep_tree, gates_path=GATES)
    rows = [line for line in block.splitlines() if line.startswith("| c0")]

    conditions = [row.split("|")[1].strip() for row in rows]
    assert conditions == [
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
    ]
    assert [row.split("|")[2].strip() for row in rows[::2]] == ["baseline"] * 5
    assert [row.split("|")[2].strip() for row in rows[1::2]] == ["tuned"] * 5


def test_render_block_reports_the_median_over_repetitions(tmp_path: Path) -> None:
    source = build_tree(tmp_path / "sweep")
    frame = pd.read_csv(source / "summary.csv")
    merged = tmp_path / "merged"
    merged.mkdir()
    frames = []
    for rep, value in ((1, 10.0), (2, 20.0), (3, 30.0)):
        cell = frame.copy()
        cell["rep"] = rep
        cell["teleop_p95_ms"] = value
        frames.append(cell)
    pd.concat(frames).to_csv(merged / "summary.csv", index=False)
    (merged / "meta.json").write_text(json.dumps({"reps": 3}))
    (merged / publish.BYPASS_FILE).write_text(json.dumps(BYPASS))

    block = publish.render_block(merged, gates_path=GATES)

    assert "| c03_l20_d100_r2000 | tuned | 20 | 100 | 2000 | 200.0 | 250.0 | 20.0 |" in block
    assert "Median over 3 repetitions per cell" in block


def test_render_block_needs_the_repetitions_from_meta(sweep_tree: Path, tmp_path: Path) -> None:
    copy = tmp_path / "published"
    copy.mkdir()
    (copy / "summary.csv").write_bytes((sweep_tree / "summary.csv").read_bytes())

    with pytest.raises(publish.PublishError, match="meta.json has no reps"):
        publish.render_block(copy, gates_path=GATES)


def test_gate_conditions_follow_the_gates_file() -> None:
    assert publish.gate_conditions(GATES) == [
        "c00_clean_d50",
        "c01_l5_d100",
        "c03_l20_d100_r2000",
        "c04_l5_d100_r800",
        "c02_l10_d100_r2000",
    ]


def test_matching_ids_bridges_the_quick_and_full_matrices() -> None:
    rows = [{"condition_id": "l20_d100_r2000"}, {"condition_id": "l5_d100"}]

    assert publish.matching_ids(rows, "c03_l20_d100_r2000") == ["l20_d100_r2000"]
    assert publish.matching_ids(rows, "c01_l5_d100") == ["l5_d100"]
    assert publish.matching_ids(rows, "c00_clean_d50") == []


def test_render_table_refuses_a_sweep_without_gate_conditions(tmp_path: Path) -> None:
    source = build_tree(tmp_path / "sweep")
    rows = publish.read_summary(source)
    for row in rows:
        row["condition_id"] = "unrelated"

    with pytest.raises(publish.PublishError, match="none of the gate conditions"):
        publish.render_table(rows, GATES)


def test_replace_block_touches_only_the_marked_region() -> None:
    text = f"# Title\n\nbefore\n{publish.BEGIN_MARKER}\nold\n{publish.END_MARKER}\nafter\n"

    updated = publish.replace_block(text, "line one\nline two")

    assert updated == (
        f"# Title\n\nbefore\n{publish.BEGIN_MARKER}\nline one\nline two\n"
        f"{publish.END_MARKER}\nafter\n"
    )


def test_replace_block_requires_both_markers() -> None:
    with pytest.raises(publish.PublishError, match="results:begin"):
        publish.replace_block(f"# Title\n{publish.BEGIN_MARKER}\nold\n", "new")


def test_readme_is_idempotent(sweep_tree: Path, tmp_path: Path) -> None:
    path = tmp_path / "README.md"
    path.write_text(f"# Title\n\n{publish.BEGIN_MARKER}\nTBD\n{publish.END_MARKER}\n\nend\n")

    first = publish.readme(sweep_tree, path, gates_path=GATES)
    second = publish.readme(sweep_tree, path, gates_path=GATES)

    assert first.changed is True
    assert second.changed is False
    assert second.block == first.block
    assert first.block in path.read_text()


def test_readme_check_mode_does_not_write(sweep_tree: Path, tmp_path: Path) -> None:
    path = tmp_path / "README.md"
    original = f"# Title\n\n{publish.BEGIN_MARKER}\nTBD\n{publish.END_MARKER}\n"
    path.write_text(original)

    result = publish.readme(sweep_tree, path, gates_path=GATES, write=False)

    assert result.changed is True
    assert path.read_text() == original


def test_cli_publishes_and_renders(
    sweep_tree: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    out = tmp_path / "published"
    readme = tmp_path / "README.md"
    readme.write_text(f"{publish.BEGIN_MARKER}\nTBD\n{publish.END_MARKER}\n")

    publish_code = publish.main(
        [
            "publish",
            str(sweep_tree),
            str(out),
            "--matrix",
            str(QUICK_MATRIX),
            "--allow-partial",
        ]
    )
    readme_code = publish.main(["readme", str(out), str(readme), "--gates", str(GATES)])
    check_code = publish.main(["readme", str(out), str(readme), "--gates", str(GATES), "--check"])

    captured = capsys.readouterr()
    assert publish_code == 0 and readme_code == 0 and check_code == 0
    assert "PUBLISHED: 7 files, 12 rows" in captured.out
    assert "README BLOCK: updated" in captured.out
    assert "README BLOCK: up to date" in captured.out
    assert EXPECTED_RESUME_LINE in readme.read_text()


def test_cli_check_fails_on_a_stale_block(sweep_tree: Path, tmp_path: Path) -> None:
    out = tmp_path / "published"
    publish.publish(
        sweep_tree, out, matrix_path=QUICK_MATRIX, allow_partial=True, repo_root=REPO_ROOT
    )
    readme = tmp_path / "README.md"
    readme.write_text(f"{publish.BEGIN_MARKER}\nold numbers\n{publish.END_MARKER}\n")

    code = publish.main(["readme", str(out), str(readme), "--gates", str(GATES), "--check"])

    assert code == 1
    assert "old numbers" in readme.read_text()


def test_cli_check_fails_after_the_published_numbers_change(
    sweep_tree: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    out = tmp_path / "published"
    publish.publish(
        sweep_tree, out, matrix_path=QUICK_MATRIX, allow_partial=True, repo_root=REPO_ROOT
    )
    readme = tmp_path / "README.md"
    readme.write_text(f"{publish.BEGIN_MARKER}\nTBD\n{publish.END_MARKER}\n")
    check = ["readme", str(out), str(readme), "--gates", str(GATES), "--check"]
    publish.readme(out, readme, gates_path=GATES)
    assert publish.main(check) == 0

    frame = pd.read_csv(out / "summary.csv")
    frame["telemetry_delivery"] = 0.5
    frame.to_csv(out / "summary.csv", index=False)

    assert publish.main(check) == 1
    assert "README BLOCK: stale" in capsys.readouterr().err


def test_cli_reports_a_clear_error_for_a_missing_directory(tmp_path: Path) -> None:
    code = publish.main(["publish", str(tmp_path / "nope"), str(tmp_path / "out")])

    assert code == 1
