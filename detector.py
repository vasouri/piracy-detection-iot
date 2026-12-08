import math

# Αρχικές τιμές κατωφλίων (σε πραγματικές μονάδες). Θα τις ρυθμίσουμε αργότερα.
D_ALARM = 1500.0        # m: ελέγχουμε μόνο σκάφη πιο κοντά από αυτό
V_CLOSING_MIN = 3.0     # m/s: ελάχιστος ρυθμός προσέγγισης
CPA_MAX = 300.0         # m: ύποπτο αν θα περάσει πιο κοντά από αυτό


def compute_features(rel_pos, rel_vel):
    """rel_pos: (x, y) του σκάφους ως προς το πλοίο, σε m.
    rel_vel: (vx, vy) του σκάφους, σε m/s. Το πλοίο θεωρείται ακίνητο."""
    rx, ry = rel_pos
    vx, vy = rel_vel
    dist = math.hypot(rx, ry)
    speed = math.hypot(vx, vy)
    dot = rx * vx + ry * vy

    closing_speed = -dot / dist if dist > 0 else 0.0
    if speed < 1e-6:
        return {"distance": dist, "closing_speed": 0.0, "tcpa": None, "cpa": dist}

    tcpa = -dot / (speed ** 2)
    if tcpa > 0:
        cpa = math.hypot(rx + vx * tcpa, ry + vy * tcpa)
    else:                       # απομακρύνεται
        cpa = dist
        tcpa = None
    return {"distance": dist, "closing_speed": closing_speed, "tcpa": tcpa, "cpa": cpa}


def rule_based_alarm(f):
    return (f["distance"] < D_ALARM
            and f["closing_speed"] > V_CLOSING_MIN
            and f["cpa"] < CPA_MAX)


if __name__ == "__main__":
    # Γρήγορος έλεγχος χωρίς CoppeliaSim
    approaching = compute_features((1000, 0), (-12.9, 0))     # πηγαίνει προς το πλοίο
    passing = compute_features((-1000, 800), (12.9, 0))       # περνά από δίπλα
    print("approaching:", approaching, "->", rule_based_alarm(approaching))
    print("passing    :", passing, "->", rule_based_alarm(passing))
