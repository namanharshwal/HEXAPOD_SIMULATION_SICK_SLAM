# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Live Interactive MuJoCo Viewer: ALL 12 Cute SEATED-ONLY Gestures on the 7 Base Spikes!
Robot stays 100% seated flush at 81.9 mm (0.00° tilt on 11/12 gestures, 0.89° max!)
with zero weight-bearing torque on the RDS3115 MG servos.

Controls (click MuJoCo window):
  1-9, 0, -, = : trigger any of the 12 seated gestures directly
  A            : auto-cycle all 12 seated gestures continuously
"""

import time
import mujoco
import mujoco.viewer
from seated_gestures_library import SEATED_GESTURES, SEATED_SHOWCASE_ORDER, clamp_seat_safe
from sit_stand_controller import SIT_POSE_REV3

KEY_MAP = {
    ord("1"): 0, ord("2"): 1, ord("3"): 2, ord("4"): 3,
    ord("5"): 4, ord("6"): 5, ord("7"): 6, ord("8"): 7,
    ord("9"): 8, ord("0"): 9, ord("-"): 10, ord("="): 11,
}


def main():
    import os
    xml = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "hexapod_spider_rev3_field.xml")
    model = mujoco.MjModel.from_xml_path(xml)
    data = mujoco.MjData(model)
    dt = 0.02
    substeps = max(1, int(round(dt / model.opt.timestep)))

    mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "sit"))
    data.ctrl[:] = SIT_POSE_REV3.copy()
    prev_cmd = SIT_POSE_REV3.copy()
    mujoco.mj_forward(model, data)

    idx = 0
    g_t = 0.0
    auto = [True]
    resting = False
    pending = [None]

    def on_key(kc):
        pending[0] = kc

    print(f"[seated_live] Auto-cycling 12 seated gestures on base spikes (81.9 mm)! Keys 1-9/0/-/= pick one, A=auto", flush=True)
    print(f">>> SEATED 1/12: {SEATED_SHOWCASE_ORDER[0].upper()} — {SEATED_GESTURES[SEATED_SHOWCASE_ORDER[0]][2]}", flush=True)

    with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        viewer.cam.distance = 0.78
        viewer.cam.azimuth = 126.0
        viewer.cam.elevation = -14.0

        while viewer.is_running():
            t0 = time.monotonic()
            if pending[0] is not None:
                kc = pending[0]
                pending[0] = None
                if kc == ord("A"):
                    auto[0] = True
                    resting = False
                    g_t = 0.0
                elif kc in KEY_MAP:
                    idx = KEY_MAP[kc]
                    auto[0] = False
                    resting = False
                    g_t = 0.0
                    gn = SEATED_SHOWCASE_ORDER[idx]
                    print(f">>> KEY GESTURE: {gn.upper()} — {SEATED_GESTURES[gn][2]}", flush=True)

            gn = SEATED_SHOWCASE_ORDER[idx]
            fn, gdur, gdesc = SEATED_GESTURES[gn]
            if resting:
                safe = clamp_seat_safe(SIT_POSE_REV3, prev_cmd)
                prev_cmd = safe
                data.ctrl[:] = safe
                for _ in range(substeps):
                    mujoco.mj_step(model, data)
                g_t += dt
                if g_t >= 0.8:
                    resting = False
                    g_t = 0.0
                    idx = (idx + 1) % len(SEATED_SHOWCASE_ORDER)
                    gn = SEATED_SHOWCASE_ORDER[idx]
                    print(f">>> SEATED {idx+1}/12: {gn.upper()} — {SEATED_GESTURES[gn][2]}", flush=True)
            else:
                safe = clamp_seat_safe(fn(g_t, gdur), prev_cmd)
                prev_cmd = safe
                data.ctrl[:] = safe
                for _ in range(substeps):
                    mujoco.mj_step(model, data)
                g_t += dt
                if g_t >= gdur:
                    g_t = 0.0
                    if auto[0]:
                        resting = True
            viewer.sync()
            el = time.monotonic() - t0
            if el < dt:
                time.sleep(dt - el)


if __name__ == "__main__":
    main()
