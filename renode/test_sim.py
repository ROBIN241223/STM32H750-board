#!/usr/bin/env python3
"""Build and smoke-test the STM32H750 USART links in Renode."""

import os
import subprocess
import sys


WORKDIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNNER = os.path.join(WORKDIR, "renode", "run_h750_serial.sh")


def main() -> int:
    print("STM32H750 Renode USART simulation")
    try:
        proc = subprocess.run(
            ["bash", RUNNER],
            cwd=WORKDIR,
            capture_output=True,
            text=True,
            timeout=120,
        )
    except FileNotFoundError as exc:
        print(f"[FAIL] Required command not found: {exc}")
        return 1
    except subprocess.TimeoutExpired as exc:
        print("[FAIL] Renode simulation timed out")
        if exc.stdout:
            print(exc.stdout if isinstance(exc.stdout, str) else exc.stdout.decode(errors="replace"))
        if exc.stderr:
            print(exc.stderr if isinstance(exc.stderr, str) else exc.stderr.decode(errors="replace"))
        return 1

    output = proc.stdout + proc.stderr
    print(output, end="" if output.endswith("\n") else "\n")
    if proc.returncode != 0:
        print(f"[FAIL] Runner exited with status {proc.returncode}")
        return proc.returncode

    expected = (
        "=== STM32H750 Flight Controller Debug UART Initialized ===",
        "[INF] [ROS2] USART2 comm initialized",
        '{"t":"h","up":0,"heap":0,"bank":0,"fw":"1.0.0"}',
        '{"t":"s","ts":0,"a":[1500,1600,1700,1800],"v":12,"tp":28.5}',
    )
    missing = [item for item in expected if item not in output]
    if missing:
        for item in missing:
            print(f"[FAIL] Expected serial output not found: {item}")
        return 1

    print("[PASS] USART1 debug output and USART2 heartbeat/sensor JSON verified")
    return 0


if __name__ == "__main__":
    sys.exit(main())
