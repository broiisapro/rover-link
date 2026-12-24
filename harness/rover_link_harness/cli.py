import importlib
import inspect
from typing import Annotated, Literal

import typer
import yaml

from rover_link_harness import __version__

Profile = Literal["baseline", "tuned", "tuned-dual"]
LossModel = Literal["bernoulli", "gemodel"]

ComposeFiles = Annotated[
    list[str] | None,
    typer.Option(
        "--compose",
        metavar="FILE",
        help=(
            "Compose file to layer over docker/compose.yaml, relative to the repository. "
            "Repeat it to add more, in order."
        ),
    ),
]

app = typer.Typer()
traces_app = typer.Typer()
app.add_typer(traces_app, name="traces", help="Manage the link traces used by realism sweeps.")


def _version_callback(value: bool) -> None:
    if value:
        typer.echo(f"rover-link {__version__}")
        raise typer.Exit()


def _not_implemented(subcommand: str) -> typer.Exit:
    typer.echo(f"ERROR: NOT IMPLEMENTED: {subcommand}", err=True)
    return typer.Exit(2)


def _error(exc: Exception) -> typer.Exit:
    message = " ".join(str(exc).split()) or type(exc).__name__
    typer.echo(f"ERROR: {message}", err=True)
    return typer.Exit(1)


def _is_module_or_parent(name: str | None, module: str) -> bool:
    """Whether name is the module itself or one of the packages it lives in."""
    return name is not None and f"{module}.".startswith(f"{name}.")


def _yaml_kind(path: str) -> object:
    """The ``kind`` of a YAML file; None lets its usual reader report a bad file."""
    try:
        with open(path, encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except (OSError, ValueError, yaml.YAMLError):
        return None
    return data.get("kind") if isinstance(data, dict) else None


def _dispatch(subcommand: str, module_name: str, options: dict[str, object]) -> None:
    full_name = f"rover_link_harness.{module_name}"
    try:
        module = importlib.import_module(full_name)
        # A main() that swallows unknown options would run the base stack and
        # label the results as if the overlays had been there.
        if options.get("compose_files") and (
            "compose_files" not in inspect.signature(module.main).parameters
        ):
            subcommand = f"{subcommand} --compose"
            raise NotImplementedError
        code = module.main(**options)
    except ModuleNotFoundError as exc:
        if _is_module_or_parent(exc.name, full_name):
            raise _not_implemented(subcommand) from None
        raise _error(exc) from None
    except NotImplementedError:
        raise _not_implemented(subcommand) from None
    except Exception as exc:
        raise _error(exc) from None
    raise typer.Exit(code)


@app.callback()
def main(
    version: Annotated[
        bool,
        typer.Option("--version", callback=_version_callback, is_eager=True),
    ] = False,
) -> None:
    pass


@app.command("probe")
def probe() -> None:
    """Check whether the netem impairment backend is available."""
    _dispatch("probe", "probe", {})


@app.command("up")
def up(
    profile: Annotated[Profile, typer.Option("--profile")] = "tuned",
    compose: ComposeFiles = None,
) -> None:
    """Start the rover and base stack."""
    options: dict[str, object] = {"action": "up", "profile": profile}
    if compose:
        options["compose_files"] = compose
    _dispatch("up", "compose", options)


@app.command("down")
def down() -> None:
    """Stop the stack."""
    _dispatch("down", "compose", {"action": "down"})


@app.command("status")
def status() -> None:
    """Show stack status."""
    _dispatch("status", "compose", {"action": "status"})


@app.command("apply")
def apply(
    loss: Annotated[float, typer.Option("--loss")] = 0.0,
    delay: Annotated[int, typer.Option("--delay")] = 0,
    jitter: Annotated[int, typer.Option("--jitter")] = 0,
    rate: Annotated[int, typer.Option("--rate")] = 0,
    loss_model: Annotated[LossModel, typer.Option("--loss-model")] = "bernoulli",
    ge_p: Annotated[float | None, typer.Option("--ge-p")] = None,
    ge_r: Annotated[float | None, typer.Option("--ge-r")] = None,
    ge_h: Annotated[float | None, typer.Option("--ge-h")] = None,
    ge_k: Annotated[float | None, typer.Option("--ge-k")] = None,
    limit: Annotated[int | None, typer.Option("--limit")] = None,
) -> None:
    """Apply an impairment to both radio interfaces."""
    _dispatch(
        "apply",
        "conditions",
        {
            "action": "apply",
            "loss": loss,
            "delay": delay,
            "jitter": jitter,
            "rate": rate,
            "loss_model": loss_model,
            "ge_p": ge_p,
            "ge_r": ge_r,
            "ge_h": ge_h,
            "ge_k": ge_k,
            "limit": limit,
        },
    )


@app.command("clear")
def clear() -> None:
    """Remove the impairment from both radio interfaces."""
    _dispatch("clear", "conditions", {"action": "clear"})


@app.command("run-condition")
def run_condition(
    matrix: Annotated[str, typer.Argument(metavar="MATRIX")],
    condition: Annotated[str, typer.Option("--condition")],
    profile: Annotated[Profile, typer.Option("--profile")],
    out: Annotated[str, typer.Option("--out", metavar="DIR")],
    rep: Annotated[int, typer.Option("--rep")] = 1,
) -> None:
    """Run one condition from a sweep matrix."""
    _dispatch(
        "run-condition",
        "sweep",
        {
            "action": "run-condition",
            "matrix": matrix,
            "condition": condition,
            "profile": profile,
            "out": out,
            "rep": rep,
        },
    )


@app.command("sweep")
def sweep(
    matrix: Annotated[str, typer.Argument(metavar="MATRIX")],
    out: Annotated[str, typer.Option("--out", metavar="DIR")],
    reps: Annotated[int, typer.Option("--reps")] = 1,
    resume: Annotated[bool, typer.Option("--resume/--no-resume")] = False,
    compose: ComposeFiles = None,
) -> None:
    """Run every cell in a sweep matrix."""
    options: dict[str, object] = {
        "action": "sweep",
        "matrix": matrix,
        "out": out,
        "reps": reps,
        "resume": resume,
    }
    if compose:
        options["compose_files"] = compose
    module_name = "realism.sweep" if _yaml_kind(matrix) == "realism" else "sweep"
    _dispatch("sweep", module_name, options)


@app.command("analyze")
def analyze(
    directory: Annotated[str, typer.Argument(metavar="DIR")],
) -> None:
    """Analyze a results directory."""
    _dispatch("analyze", "analysis", {"directory": directory})


@app.command("gate")
def gate(
    directory: Annotated[str, typer.Argument(metavar="DIR")],
    gates: Annotated[str, typer.Option("--gates", metavar="FILE")],
) -> None:
    """Evaluate gates against analyzed results."""
    module_name = "realism.gates" if _yaml_kind(gates) == "realism" else "gates"
    _dispatch("gate", module_name, {"directory": directory, "gates": gates})


@app.command("report")
def report(
    directory: Annotated[str, typer.Argument(metavar="DIR")],
    resume_line: Annotated[bool, typer.Option("--resume-line/--no-resume-line")] = False,
    compare: Annotated[
        str | None,
        typer.Option("--compare", metavar="DIR", help="Compare with the results in DIR."),
    ] = None,
) -> None:
    """Render a markdown report for a results directory."""
    if compare is not None:
        if resume_line:
            raise typer.BadParameter("--resume-line cannot be combined with --compare")
        _dispatch("report", "realism.report", {"dir": directory, "compare": compare})
    _dispatch("report", "report", {"directory": directory, "resume_line": resume_line})


@app.command("bypass-check")
def bypass_check(
    out: Annotated[str, typer.Option("--out", metavar="FILE")],
) -> None:
    """Run the link-bypass and failsafe check."""
    _dispatch("bypass-check", "bypass", {"out": out})


@app.command("demo")
def demo(
    rrd: Annotated[str, typer.Option("--rrd", metavar="FILE")],
    duration: Annotated[int, typer.Option("--duration")] = 60,
) -> None:
    """Run the scripted demo storyline."""
    _dispatch("demo", "demo", {"duration": duration, "rrd": rrd})


@app.command("rrd-check")
def rrd_check(
    file: Annotated[str, typer.Argument(metavar="FILE")],
) -> None:
    """Check that a recording contains every required entity."""
    _dispatch("rrd-check", "rrd", {"file": file})


@app.command("scenario")
def scenario(
    file: Annotated[str, typer.Argument(metavar="FILE")],
    out: Annotated[str, typer.Option("--out", metavar="DIR")],
) -> None:
    """Run a scripted scenario and record its result."""
    _dispatch("scenario", "scenario", {"file": file, "out": out})


@traces_app.command("fetch")
def traces_fetch(
    offline: Annotated[
        bool, typer.Option("--offline", help="Use only what is already on disk.")
    ] = False,
) -> None:
    """Fetch the link traces."""
    _dispatch("traces fetch", "traces.fetch", {"offline": offline})
