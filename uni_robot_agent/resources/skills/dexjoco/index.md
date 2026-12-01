# DexJoCo arm and hand control

Inspect the front and wrist RGB views before acting on the `pick_bucket` task.

In Direct, use `move` with the latest state version, an absolute world TCP pose
and all sixteen named finger targets. Reuse the intended finger targets while
moving an object. When available, use `hold` to maintain the entry wrist pose and finger drive
targets. Inspect the returned state and images for tracking error or slip.

In Hybrid, use `actor_act` for a bounded manipulation phase with the active
groups reported by its schema. Describe the local physical effect you want.
A shorter `actions_per_chunk` allows more frequent observation and review.
`max_chunks` bounds repeated inference under one instruction. Review modes
are student and stop, and constraints are empty.

TCP targets and sixteen finger position targets are applied together. The hand
has no single open/closed state. Contact, finger closure and target tracking alone
do not establish stable attachment. Check object motion and the required final
relation in subsequent images.

If motion fails or the scene becomes ambiguous, observe again and revise the
local instruction. Do not repeatedly issue an unchanged action after an unknown
execution acknowledgement; the harness must reconcile it first.

Call finish after the task's visible requirements are satisfied or after an
unrecoverable failure. The native evaluator records the official result; a
finish claim or reviewer phase_complete does not set that result.
