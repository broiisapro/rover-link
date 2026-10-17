import sys


def main(**options: object) -> int:
    raise NotImplementedError


if __name__ == "__main__":
    print("ERROR: NOT IMPLEMENTED: render_zenoh", file=sys.stderr)
    raise SystemExit(2)
