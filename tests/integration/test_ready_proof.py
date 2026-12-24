import pytest
from test_video_options import option_stack

pytestmark = pytest.mark.docker


def ready(stack, timeout="30"):
    done = stack.compose("exec", "-T", "base", "/opt/rl/ready.sh", "--timeout", timeout)
    print(done.stdout.strip().splitlines()[-1])
    return done.stdout


@pytest.mark.parametrize("fec", [True, False])
def test_ready(fec):
    with option_stack({"fec_enabled": fec}) as stack:
        assert "\nREADY:" in "\n" + ready(stack)
        stopped = stack.rover("pkill", "-f", "encoder_node")
        assert stopped.returncode == 0, stopped.stderr
        assert "NOT READY: missing: /rl/video/frames" in ready(stack, "15")
