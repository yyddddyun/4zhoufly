"""Two-board software-in-loop tests. No HAL, programmer, UART or physical radio."""
from pathlib import Path
from arm_test import run_test


if __name__ == "__main__":
    source = Path(__file__).with_name("system_sim.c").read_text(encoding="ascii")
    for case in range(8):
        status = run_test(f"#define SCENARIO {case}\n" + source, "../../ToyRC/src/sticks",
                          "control_tick", "remote", "pipeline", "attitude", "vertical",
                          "cascade", "telemetry", "drive_auto")
        if status:
            raise SystemExit(status)
