"""Engineering sizing before geometry: the numbers a mechanical engineer works out first, so a part's size comes
from its job (Dec 9, the owner: "the sizing of the gripper should probably be engineering consideration").
Datasheet figures are the maker's; each function returns its inputs, results and plain-words warnings."""
import math

G = 9.81

# (maker datasheets: Damiao DM-J4310-2EC / J4340; HIWIN MGN miniature rails, static moments of one carriage)
MOTORS = {"damiao_j4310": {"rated_nm": 3.0, "peak_nm": 7.0, "rated_rpm": 120.0},
          "damiao_j4340": {"rated_nm": 9.0, "peak_nm": 27.0, "rated_rpm": 52.0}}
RAILS = {"MGN7": {"mp_nm": 2.0, "my_nm": 2.0, "mr_nm": 2.9},
         "MGN9": {"mp_nm": 7.6, "my_nm": 7.6, "mr_nm": 11.7},
         "MGN12": {"mp_nm": 15.6, "my_nm": 15.6, "mr_nm": 25.8}}


def rack_pinion_gripper(motor: str, module: float, teeth: int, payload_kg: float, max_object_mm: float,
                        rail: str = "MGN9", mu: float = 0.4, safety: float = 2.0, reach_margin_mm: float = 20.0,
                        rail_safety: float = 2.0) -> dict:
    """A parallel gripper whose pinion drives two racks (one finger each): the force each finger gets from the
    motor, the force it needs to hold ``payload_kg`` by friction (``mu``, ``safety``), the stroke for
    ``max_object_mm``, the finger reach that wraps it, and the rail's pitch moment at that reach - with the motor
    torque limit that keeps the rail inside its rating."""
    m = MOTORS[motor]
    r = module * teeth / 2.0 / 1000.0                    # pitch radius, m
    f_rated = m["rated_nm"] / (2 * r)                    # per finger: the pinion's torque split over two racks
    f_need = payload_kg * G * safety / (2 * mu)
    reach = max_object_mm + reach_margin_mm              # finger length past its carriage, mm
    m_need = f_need * reach / 1000.0
    m_rated = f_rated * reach / 1000.0
    rail_ok = RAILS[rail]["mp_nm"] / rail_safety
    t_limit = rail_ok / (reach / 1000.0) * 2 * r         # motor torque that keeps the rail at its safe moment
    speed = m["rated_rpm"] * 2 * math.pi / 60 * r * 1000  # finger speed, mm/s
    warn = []
    if f_rated < f_need:
        warn.append(f"the motor's rated torque gives {f_rated:.0f} N a finger, under the {f_need:.0f} N the payload "
                    f"needs: a smaller pinion or a stronger motor")
    if m_need > rail_ok:
        warn.append(f"{rail}: {m_need:.1f} N m at the needed grip exceeds its {rail_ok:.1f} N m safe pitch moment: "
                    f"a bigger rail or shorter fingers")
    if m_rated > rail_ok:
        warn.append(f"{rail}: the motor's full torque puts {m_rated:.1f} N m on it ({rail_ok:.1f} safe): cap the "
                    f"gripper motor at {t_limit:.2f} N m in firmware")
    return {"pitch_radius_mm": r * 1000, "force_per_finger_rated_n": round(f_rated, 1),
            "force_needed_n": round(f_need, 1), "stroke_per_finger_mm": max_object_mm / 2,
            "reach_mm": reach, "rail_moment_at_need_nm": round(m_need, 2), "rail_safe_nm": rail_ok,
            "motor_torque_cap_nm": round(t_limit, 2), "finger_speed_mm_s": round(speed),
            "warnings": warn}
