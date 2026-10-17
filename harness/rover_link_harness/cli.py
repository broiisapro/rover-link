import importlib
from typing import Annotated, Literal

import typer

from rover_link_harness import __version__

Profile = Literal["baseline", "tuned"]
LossModel = Literal["bernoulli", "gemodel"]

app = typer.Typer()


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


def _dispatch(subcommand: str, module_name: str, options: dict[str, object]) -> None:
    try:
        module = importlib.import_module(f"rover_link_harness.{module_name}")
        code = module.main(**options)
    except ModuleNotFoundError as exc:
        if exc.name == f"rover_link_harness.{module_name}":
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
) -> None:
    """Start the rover and base stack."""
    _dispatch("up", "compose", {"action": "up", "profile": profile})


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
) -> None:
    """Run every cell in a sweep matrix."""
    _dispatch(
        "sweep",
        "sweep",
        {
            "action": "sweep",
            "matrix": matrix,
            "out": out,
            "reps": reps,
            "resume": resume,
        },
    )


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
    _dispatch("gate", "gates", {"directory": directory, "gates": gates})


@app.command("report")
def report(
    directory: Annotated[str, typer.Argument(metavar="DIR")],
    resume_line: Annotated[bool, typer.Option("--resume-line/--no-resume-line")] = False,
) -> None:
    """Render a markdown report for a results directory."""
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
