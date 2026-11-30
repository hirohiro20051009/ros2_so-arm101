# The gripper joint zero of the generated URDF is moved to the real arm's closed jaw.
#
# Upstream's q = 0 is a pose about 0.21 rad open from the closed jaw. The real driver reports the closed jaw as about
# 0.0118 rad (its gripper value is a 0..100 % opening mapped to 0..1.745 rad, raw = min -> 0 rad; the driver and the
# calibration are not changed). Basis of the number: the minimum vertex distance between the jaw parts of the two jaw
# meshes of the upstream URDF (fixed jaw wrist_roll_follower_so101_v1.stl, moving jaw moving_jaw_so101_v1.stl), computed
# while sweeping the gripper angle, is about 0 at the upstream q = -0.21 .. -0.22 rad (it is ~16 mm at q = 0.0118).
# It is measured on vertices, so the accuracy is about +-0.01 rad.
# New q = 0 is the old q = -GRIPPER_ZERO_SHIFT_RAD, so the joint origin rotation becomes R_orig * Rz(-shift).
# The new rpy was computed with numpy (R_orig * Rz(-0.21), converted back to rpy; matrix error 6e-17):
#   (1.5708, -5.24284e-08, -1.41553e-15) -> (1.57080008, 0.209999948, 7.82915904e-07)
# Used by gen_urdf.cmake (replace) and check_generated.cmake (reverse), so that they cannot disagree.
set(GRIPPER_ZERO_SHIFT_RAD "0.21")
set(GRIPPER_ORIGIN_ORIG "<origin xyz=\"0.0202 0.0188 -0.0234\" rpy=\"1.5708 -5.24284e-08 -1.41553e-15\"/>")
set(GRIPPER_ORIGIN_NEW "<origin xyz=\"0.0202 0.0188 -0.0234\" rpy=\"1.57080008 0.209999948 7.82915904e-07\"/>")
# XML comment put right before the gripper joint of the generated URDF (so that a reader of the file sees the change).
set(GRIPPER_JOINT_ORIG "<joint name=\"gripper\" type=\"revolute\">")
set(GRIPPER_JOINT_NEW "<!-- so_arm101: the rotation of this joint's origin differs from the upstream file by Rz(-${GRIPPER_ZERO_SHIFT_RAD} rad), so that q = 0 is the closed jaw of the real arm (the driver reports about 0.0118 rad when closed; upstream's q = 0 is about 0.21 rad open). The driver value is not changed. See third_party/SO-ARM100/SOURCE.md. -->\n  ${GRIPPER_JOINT_ORIG}")
