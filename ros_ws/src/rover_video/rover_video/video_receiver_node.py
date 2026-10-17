"""Base-side video receiver. Stub until the video workstream lands."""

from rover_link_common.stub import run_stub


def main() -> None:
    run_stub("rover_video", "video_receiver_node")


if __name__ == "__main__":
    main()
