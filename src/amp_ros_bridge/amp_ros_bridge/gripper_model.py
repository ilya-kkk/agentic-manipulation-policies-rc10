"""PGC-140-50 jaw geometry. Joint travel and the gap between the fingertips are different."""

MASTER_JOINT = "pgc_finger"
MIMIC_JOINT = "pgc_finger_mimic"
FINGER_JOINTS = (MASTER_JOINT, MIMIC_JOINT)
COMMAND_JOINTS = (MASTER_JOINT,)
FINGER_LINKS = ("left_finger", "right_finger")
PAD_LINKS = tuple(link + "_pad" for link in FINGER_LINKS)

# 0 is the closed stop. Each side then travels the catalog 25 mm.
FINGER_CLOSED = 0.0
FINGER_OPEN = 0.025
FINGER_LIMITS = {name: (FINGER_CLOSED, FINGER_OPEN) for name in FINGER_JOINTS}

# Inner-face gap of the stock fingertips, measured on the manufacturer STL.
GAP_CLOSED = 0.0017
MAX_JAW_GAP = GAP_CLOSED + 2.0 * FINGER_OPEN
# Apple normalizes 0 open .. 1 closed over the maximum jaw opening.
STROKE_M = MAX_JAW_GAP
EMPTY_MARGIN_M = 0.008
HELD_BELOW = 1.0 - EMPTY_MARGIN_M / STROKE_M
OPEN_JOINT_SUM_M = 2.0 * FINGER_OPEN - EMPTY_MARGIN_M

# Catalog: 25 mm of finger travel in 0.7 s, grip force 40-140 N. Not URDF velocity=1.
FINGER_VELOCITY_M_S = 0.025 / 0.7
GRIP_FORCE_MIN_N = 40.0
GRIP_FORCE_MAX_N = 140.0
DEFAULT_FORCE_N = 80.0

# Center of the fingertip contact patch in the tool0 frame.
TCP_IN_TOOL_Z = 0.1235


def jaw_gap(fingers):
    """Return (fingertip gap, joint sum) from the two measured prismatic positions."""
    left = float(fingers[0])
    right = float(fingers[1])
    return GAP_CLOSED + left + right, left + right


def normalized_reading(gap):
    return min(1.0, max(0.0, 1.0 - float(gap) / STROKE_M))


# Apple linear-jaw gap = stroke * (1 - reading). At both joint stops
# the stock pads retain GAP_CLOSED; advertising 1.0 would mean zero gap.
CLOSED_EMPTY_READING = normalized_reading(GAP_CLOSED)
