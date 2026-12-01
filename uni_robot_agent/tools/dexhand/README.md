# Coordinated arm and hand control

`move(arm_targets, hand_targets, state_version, profile="standard", max_steps=24)`
tracks absolute world TCP poses and named finger targets for up to 120 control
periods per call. A fixed wrist goal allows reshaping the hand in place. Repeat
the desired finger targets to maintain grasp effort during transport. Use
`precision` near contact. The result includes final observations, the stop
reason, the number of acknowledged steps and maximum measured errors.
A contact can prevent finger arrival even during a successful grasp.

`hold(state_version, steps=1)` maintains each wrist's measured pose at entry and
the active finger drive targets for 1–40 control periods. It returns the number
of executed steps, duration, stop reason and final observations. Use the images
to check whether an object settled or slipped. The tool requires hand devices
that publish their effective drive targets as `joint_targets_rad`.
