#!/usr/bin/env python3
"""Build and run a separate Renode test for the four TIM2 motor PWM pins."""

import os
import subprocess
import sys


WORKDIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
C_DEFS = "-DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H750xx -DRENODE_SIMULATION"


def run(command: list[str], timeout: int) -> int:
    print("$ " + " ".join(command), flush=True)
    try:
        result = subprocess.run(command, cwd=WORKDIR, timeout=timeout, check=False)
    except FileNotFoundError as exc:
        print(f"[FAIL] Required command not found: {exc}", file=sys.stderr)
        return 127
    except subprocess.TimeoutExpired:
        print(f"[FAIL] Command timed out after {timeout}s: {command[0]}", file=sys.stderr)
        return 124
    return result.returncode


def main() -> int:
    jobs = os.environ.get("JOBS", "4")
    build_result = run(
        [
            "make",
            f"-j{jobs}",
            "RENODE_GPIO_PWM_TEST=1",
            f"C_DEFS={C_DEFS}",
        ],
        timeout=300,
    )
    if build_result != 0:
        return build_result

    return run(["renode-test", "renode/test_gpio_pwm.robot"], timeout=300)


if __name__ == "__main__":
    sys.exit(main())
