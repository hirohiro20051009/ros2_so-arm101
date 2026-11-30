# The gripper joint zero of the generated URDF is moved to the real arm's closed jaw.
#
# Upstream's q = 0 is a pose about 0.21 rad open from the closed jaw. The real driver reports the closed jaw as about
# 0.0118 rad (its gripper value is a 0..100 % opening mapped to 0..1.745 rad, raw = min -> 0 rad; the driver and the
# calibration are not changed). Source of the number: ~/gripper_opening_survey.md (jaw-part vertex distance of the two
# jaw STL meshes vs q: it reaches ~0 at q = -0.21 .. -0.22 rad, and is ~16 mm at q = 0.0118).
# New q = 0 is the old q = -GRIPPER_ZERO_SHIFT_RAD, so the joint origin rotation becomes R_orig * Rz(-shift).
# The new rpy was computed with numpy (R_orig * Rz(-0.21), converted back to rpy; matrix error 6e-17):
#   (1.5708, -5.24284e-08, -1.41553e-15) -> (1.57080008, 0.209999948, 7.82915904e-07)
# Used by gen_urdf.cmake (replace) and check_generated.cmake (reverse), so that they cannot disagree.
set(GRIPPER_ZERO_SHIFT_RAD "0.21")
set(GRIPPER_ORIGIN_ORIG "<origin xyz=\"0.0202 0.0188 -0.0234\" rpy=\"1.5708 -5.24284e-08 -1.41553e-15\"/>")
set(GRIPPER_ORIGIN_NEW "<origin xyz=\"0.0202 0.0188 -0.0234\" rpy=\"1.57080008 0.209999948 7.82915904e-07\"/>")
