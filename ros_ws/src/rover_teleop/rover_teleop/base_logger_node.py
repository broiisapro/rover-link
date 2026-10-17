"""Base-side telemetry and science logger. Stub until the teleop workstream lands."""

from rover_link_common.stub import run_stub


def main() -> None:
    run_stub("rover_teleop", "base_logger_node")


if __name__ == "__main__":
    main()
