# Compile the production yaw controller with native sensor stubs and run isolated regression cases.
import argparse
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def function(source, name):
    match = re.search(r"float " + name + r"\([^)]*\)\s*\{", source)
    if not match:
        raise RuntimeError(f"Function not found: {name}")
    end = match.end()
    depth = 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--clang", default=shutil.which("clang") or r"C:\Program Files\LLVM\bin\clang.exe")
    args = parser.parse_args()
    management = (ROOT / "Core/Inc/management.h").read_text(encoding="utf-8-sig")
    imu = re.search(r"typedef struct\s*\{[^{}]*\} imu_t;", management).group()
    constants = "\n".join(re.findall(r"^#define (?:MAIN_LOOP_CYCLE|VISION_AGE_LIMIT_MS) .*", management, re.M))
    dead_zone = re.search(r"^#define THETA_CONTROL_DEAD_ZONE_RADIAN .*", (ROOT / "Core/Inc/control_theta.h").read_text(), re.M).group()
    utilities = (ROOT / "Core/Src/util.c").read_text(encoding="utf-8-sig")
    with tempfile.TemporaryDirectory(prefix="orion_yaw_") as folder:
        build = Path(folder)
        (build / "control_theta.h").write_text("""#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "robot_packet.h"
""" + constants + "\n" + dead_zone + "\n" + imu + """
typedef struct { uint32_t system_time_ms; int main_mode; } system_t;
typedef struct { struct { bool enabled; } latency_check; } debug_t;
typedef struct { bool connected_ai, connected_cm4; uint32_t latest_ai_cmd_update_time; } connection_t;
typedef struct { float yaw_rps, yaw_rps_drag; } target_t;
enum { MAIN_MODE_CMD_DEBUG_MODE = 2 };
void yawFilter(system_t *, debug_t *, imu_t *, RobotCommandV2 *, connection_t *);
void thetaControl(RobotCommandV2 *, imu_t *, target_t *);
""", encoding="utf-8")
        (build / "icm20602_spi.h").write_text("#pragma once\nvoid ICM20602_read_IMU_data(float, float *);\nfloat ICM20602_normAngle(float);\n")
        (build / "util.h").write_text("#pragma once\nfloat getAngleDiff(float, float);\nfloat clampSize(float, float);\n")
        (build / "utilities.c").write_text("#include <math.h>\n" + "\n".join(function(utilities, name) for name in ("normalizeAngle", "getAngleDiff", "clampSize")))
        executable = build / "test_yaw_filter.exe"
        cases = ("snap_positive", "snap_negative", "below_positive", "below_negative", "above_positive", "above_negative", "one_degree", "wrap", "shortest", "guards", "startup", "latency_check", "rotate_positive", "rotate_negative_fractional", "rotate_full_history", "rotate_full_history_negative", "changing_rotation")
        for optimization in ("-O2", "-Ofast"):
            subprocess.run([args.clang, "-std=c17", "-D_USE_MATH_DEFINES", optimization, "-Wall", "-Wextra", "-Werror", "-I" + str(build), "-I" + str(ROOT / "Core/Inc"), str(ROOT / "Tests/test_yaw_filter.c"), str(ROOT / "Core/Src/control_theta.c"), str(build / "utilities.c"), "-o", str(executable)], check=True)
            for case in cases:
                subprocess.run([str(executable), case], check=True)
            print(f"{optimization}: {len(cases)} yaw regression cases passed", flush=True)


if __name__ == "__main__":
    main()
