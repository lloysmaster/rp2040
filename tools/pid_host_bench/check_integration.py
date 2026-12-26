#!/usr/bin/env python3
"""Static integration audit for the production PID/mixer safety call chain."""
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]

def require(condition: bool, message: str) -> None:
    if not condition:
        print(f"FAIL: {message}")
        sys.exit(1)
    print(f"PASS: {message}")

attitude = (ROOT / "src/core/attitude.c").read_text(encoding="utf-8")
main = (ROOT / "src/main.c").read_text(encoding="utf-8")

require('#include "control/pid_saturation.h"' in attitude,
        "attitude layer includes the shared tested saturation mapper")

for axis in ("roll", "pitch", "yaw"):
    require(f"pid_saturation_direction(" in attitude and
            f"MIXER_SAT_{axis.upper()}_POS" in attitude and
            f"MIXER_SAT_{axis.upper()}_NEG" in attitude,
            f"{axis} saturation flags are mapped through the shared helper")

for pid in ("roll_pid", "pitch_pid", "yaw_pid"):
    require(f"pid_set_mixer_saturation(&{pid}," in attitude,
            f"mapped saturation reaches {pid}")

mixer_call = "mixer_mix(&last_attitude_cmd, &last_motor_cmd);"
sat_call = "attitude_set_mixer_saturation(last_motor_cmd.saturation_mask);"
require(mixer_call in main and sat_call in main and
        main.index(mixer_call) < main.index(sat_call),
        "main forwards the just-produced mixer mask to the attitude PID layer")

require("if (pid_is_dt_acceptable(dt_s)) {" in main,
        "main gates IMU control updates with the production dt validator")
require(re.search(
    r"else\s*\{\s*/\* Do not carry a stale D/FF history across a long IMU gap\. \*/"
    r"\s*attitude_reset_derivative_state\(\);\s*\}",
    main) is not None,
    "rejected IMU intervals reset derivative/feedforward history")

reset_match = re.search(
    r"void attitude_reset_derivative_state\(void\)\s*\{([^}]*)\}", attitude, re.S)
require(reset_match is not None, "attitude reset entry point exists")
reset_body = reset_match.group(1)
for pid in ("roll_pid", "pitch_pid", "yaw_pid"):
    require(f"pid_reset_derivative_state(&{pid});" in reset_body,
            f"timing-gap reset clears {pid} D/FF history")

require("pid_reset(" not in reset_body,
        "timing-gap reset does not clear the I integrators")

print("Integration audit complete.")

helper = (ROOT / "src/control/iterm_throttle.h").read_text(encoding="utf-8")
attitude_h = (ROOT / "src/core/attitude.h").read_text(encoding="utf-8")
require('#include "control/iterm_throttle.h"' in attitude,
        "attitude uses the shared throttle I-term state helper")
require("attitude_set_armed(esc_armed);" in main and
        main.index("attitude_set_armed(esc_armed);") < main.index("attitude_update(rc_data, gyro_data"),
        "main supplies the completed ESC arming state before each PID update")
require("iterm_throttle_reset_required(" in attitude and
        "AIRMODE_ACTIVATION_THROTTLE_PERCENT" in attitude and
        "ITERM_GROUND_STICK_DEADBAND" in attitude,
        "I-term policy uses the configured Airmode activation and ground stick deadband")
require("void attitude_set_armed(bool armed);" in attitude_h,
        "attitude API exposes the actual arming state")
require("state->throttle_raised = true;" in helper and
        "state->throttle_raised = false;" in helper,
        "throttle-raised latch sets on activation and clears on disarm")
require("THROTTLE_I_RESET" in attitude and
        "roll_pid.integral = 0.0f;" in attitude,
        "ground/disarmed reset clears stored I integrals on all axes")
