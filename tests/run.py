"""Build and run the firmware logic with a small HAL stub. No board is used."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
SOURCES = [
    "Common/nrf24.c",
    "GestureGlove/Core/Src/mpu6050.c",
    "GestureGlove/Core/Src/gesture.c",
    "GestureGlove/Core/Src/nrf24l01.c",
    "DroneReceiver_new/Core/Src/nrf24l01_receiver.c",
    "DroneReceiver_new/Core/Src/gesture_mapper.c",
    "DroneReceiver_new/Core/Src/msp_protocol.c",
    "DroneReceiver_new/test_msp.c",
    "tests/test_control.c",
    "tests/test_imu.c",
    "tests/test_radio.c",
]


def main():
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / ("check.exe" if os.name == "nt" else "check")
        subprocess.run([
            os.environ.get("CC", "gcc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-Itests", "-ICommon", "-IGestureGlove/Core/Inc", "-IDroneReceiver_new/Core/Inc",
            *SOURCES, "-lm", "-o", str(exe),
        ], cwd=ROOT, check=True)
        subprocess.run([str(exe), *sys.argv[1:]], check=True)


if __name__ == "__main__":
    main()
