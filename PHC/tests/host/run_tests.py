"""Run control and peripheral regressions with a host GCC and mocked HAL."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    tests = Path(__file__).resolve().parent
    project = tests.parents[1]
    compiler = os.environ.get("HOST_CC") or shutil.which("gcc")
    if not compiler:
        raise SystemExit("Host GCC was not found. Add gcc to PATH or set HOST_CC.")

    flags = [compiler, "-std=c99", "-Wall", "-Wextra", "-Werror"]
    if os.name == "nt":
        flags.append("-static")
    flags += ["-I", str(tests / "include"), "-I", str(project / "Core/Inc")]

    with tempfile.TemporaryDirectory(prefix="phc-host-tests-") as temporary:
        build = Path(temporary)
        # Compile the actual static debug function rather than a duplicate of it.
        main_source = (project / "Core/Src/main.c").read_text(encoding="utf-8")
        start = main_source.index("static void UART_Debug_Update(void)")
        end = main_source.index("/* USER CODE END 0 */", start)
        uart_test = build / "uart_test.c"
        uart_test.write_text(
            (tests / "uart_preamble.c").read_text(encoding="utf-8")
            + main_source[start:end]
            + (tests / "uart_tests.c").read_text(encoding="utf-8"),
            encoding="utf-8",
        )

        cases = [
            ("control", ["mpu6050.c", "encoder.c", "balance.c"],
             tests / "control_test.c", [[]]),
            ("oled", ["oled.c"], tests / "oled_test.c", [[], ["1"], ["2"]]),
            ("motor", ["tb6612.c"], tests / "motor_test.c", [[]]),
            ("uart", ["balance.c"], uart_test, [[]]),
        ]
        for name, sources, harness, arguments in cases:
            executable = build / (name + (".exe" if os.name == "nt" else ""))
            command = flags + [str(project / "Core/Src" / s) for s in sources]
            command += [str(harness), "-lm", "-o", str(executable)]
            subprocess.run(command, check=True, cwd=project)
            for args in arguments:
                subprocess.run([str(executable), *args], check=True, cwd=project)


if __name__ == "__main__":
    main()
