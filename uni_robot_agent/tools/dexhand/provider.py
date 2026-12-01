"""Acknowledged coordinated arm and dexterous-hand execution."""
from __future__ import annotations

from typing import Any

import numpy as np

from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.services.environment.device_contracts import CoordinatedDeviceStep, DeviceReply, DeviceRequest
from uni_robot_agent.tools.gripper.contracts import MOTION_PROFILES
from uni_robot_agent.tools.gripper.pose import pose_waypoint, quaternion_distance
from uni_robot_agent.tools.presentation import state_for_model
from uni_robot_agent.tools.scene.perception import snapshot_images, snapshot_metadata
from uni_robot_agent.tools.toolkit import ActionOutcome, ToolOutput, ToolProvider, ToolSpec, bind_tools, schema

VECTOR = {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}
POSE = schema({"position": VECTOR, "quaternion": {
    "type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4}},
    ("position", "quaternion"))


def tool_policies() -> dict[str, ToolExecutionPolicy]:
    return {name: ToolExecutionPolicy(resource_key="episode", concurrency="exclusive",
                                      return_mode="background", mutates_world=True)
            for name in ("move", "hold")}


class DexHandTools(ToolProvider):
    provider_id = "dexhand"

    def __init__(self, episode: Any) -> None:
        self.episode = episode
        devices = episode.description.environment.devices
        self.arms = [d.name for d in devices if d.kind == "arm" and "coordinated_step" in d.capabilities]
        self.hands = [d for d in devices if d.kind == "hand" and "coordinated_step" in d.capabilities]
        self.assembly = next(d.name for d in devices if d.kind == "assembly" and "coordinated_step" in d.capabilities)

    def get_tools(self) -> list:
        state_version = {"type": "integer", "minimum": 0}
        hand_targets = schema({hand.name: schema({joint: {"type": "number"}
            for joint in hand.joint_names}, hand.joint_names) for hand in self.hands},
            [hand.name for hand in self.hands])
        move = ToolSpec("move",
            "Move each wrist toward an absolute world TCP pose (metres, wxyz) while applying complete "
            "named hand targets in radians. Reuse the desired finger targets to maintain a grasp. "
            "Use precision near contact. This tracks setpoints without collision planning. "
            "Returns final RGB, measured state, errors and stop reason. Contact may prevent finger arrival.",
            schema({"arm_targets": schema({name: POSE for name in self.arms}, self.arms),
                "hand_targets": hand_targets, "state_version": state_version,
                "profile": {"type": "string", "enum": list(MOTION_PROFILES), "default": "standard"},
                "max_steps": {"type": "integer", "minimum": 1, "maximum": 120, "default": 24}},
                ("arm_targets", "hand_targets", "state_version")))
        specs = [move]
        if self.hands and all("joint_targets_rad" in hand.capabilities for hand in self.hands):
            specs.append(ToolSpec("hold",
                "Hold the entry wrist poses and existing finger drive targets for 1–40 control periods. "
                "Returns final RGB, state, executed steps and stop reason. Inspect the object for slipping.",
                schema({"state_version": state_version,
                        "steps": {"type": "integer", "minimum": 1, "maximum": 40, "default": 1}},
                       ("state_version",))))
        return bind_tools(specs, provider_id=self.provider_id, handlers={"move": self.move, "hold": self.hold},
                          invoke=self.invoke)

    def invoke(self, handler: Any, **arguments: Any) -> ToolOutput:
        before = self.episode.state.state_version
        output = self.episode.invoke(handler, **arguments)
        if not output.success:
            uncertain = self.episode.env.uncertain or output.extra.get("execution_uncertain", False)
            moved = self.episode.state.state_version != before
            output.extra.update(state=state_for_model(self.episode.state.model_dump(mode="json")))
            output.extra["no_execution"] = not moved and not uncertain
            output.action = ActionOutcome(complete=False,
                executed="unknown" if uncertain else "some" if moved else "none")
        return output

    def move(self, *, arm_targets: dict, hand_targets: dict, state_version: int,
             profile: str = "standard", max_steps: int = 24) -> ToolOutput:
        self.episode.require_active()
        limits = MOTION_PROFILES[profile]
        commands = {name: self.episode.state.devices[name]["control_pose"] for name in arm_targets}
        executed = 0
        duration = 0.0
        reason = "max_steps"
        for _ in range(max_steps):
            for name, goal in arm_targets.items():
                pose = commands[name]
                point = pose_waypoint([*pose["position"], *pose["quaternion"]],
                    goal["position"], goal["quaternion"], max_step_m=limits.max_step_m,
                    rotation_radius_m=0, max_rotation_rad=limits.orientation_tolerance_rad)
                commands[name] = {"position": point[:3].tolist(), "quaternion": point[3:].tolist()}
            reply = self._device_step(commands, hand_targets, state_version)
            state = reply.state_after
            state_version = state.state_version
            executed += reply.feedback["steps_executed"]
            duration += reply.feedback.get("duration_s", 0.0)
            position_error, angle_error, finger_error = self._errors(state.devices, arm_targets, hand_targets)
            if reply.execution_status != "completed" or reply.feedback.get("stop_reason"):
                reason = reply.feedback.get("stop_reason") or reply.execution_status
                break
            if state.ended:
                reason = "native_terminal"
                break
            if (position_error <= limits.position_tolerance_m and
                    angle_error <= limits.orientation_tolerance_rad and finger_error <= 0.05):
                reason = "target_reached"
                break
        feedback = {**reply.feedback, "stop_reason": reason, "steps_executed": executed, "duration_s": duration,
                    "max_position_error_m": position_error, "max_orientation_error_rad": angle_error,
                    "max_finger_error_rad": finger_error}
        reply = reply.model_copy(update={"feedback": feedback})
        self.episode.publish(reply)
        return self._output(reply, complete=reason == "target_reached")

    def hold(self, *, state_version: int, steps: int = 1) -> ToolOutput:
        self.episode.require_active()
        devices = self.episode.state.devices
        poses = {name: devices[name]["control_pose"] for name in self.arms}
        joints = {hand.name: devices[hand.name]["joint_targets_rad"] for hand in self.hands}
        executed = 0
        duration = 0.0
        reason = "requested_step_budget"
        for _ in range(steps):
            reply = self._device_step(poses, joints, state_version)
            state_version = reply.state_after.state_version
            executed += reply.feedback["steps_executed"]
            duration += reply.feedback.get("duration_s", 0.0)
            if reply.execution_status != "completed" or reply.feedback.get("stop_reason"):
                reason = reply.feedback.get("stop_reason") or reply.execution_status
                break
            if reply.state_after.ended:
                reason = "native_terminal"
                break
        feedback = {**reply.feedback, "stop_reason": reason, "requested_steps": steps,
                    "steps_executed": executed, "duration_s": duration}
        reply = reply.model_copy(update={"feedback": feedback})
        self.episode.publish(reply)
        return self._output(reply, complete=executed == steps and reply.execution_status == "completed"
                            and reason in {"requested_step_budget", "native_terminal"})

    @staticmethod
    def _errors(devices: dict, arms: dict, hands: dict) -> tuple[float, float, float]:
        poses = [(devices[name]["control_pose"], goal) for name, goal in arms.items()]
        position = max(float(np.linalg.norm(np.subtract(p["position"], g["position"]))) for p, g in poses)
        angle = max(quaternion_distance(p["quaternion"], g["quaternion"]) for p, g in poses)
        finger = max(abs(devices[name]["joint_positions_rad"][joint] - target)
                     for name, joints in hands.items() for joint, target in joints.items())
        return position, angle, finger

    def _device_step(self, poses: dict, joints: dict, state_version: int) -> DeviceReply:
        command = CoordinatedDeviceStep(device=self.assembly, poses=poses, joints=joints)
        reply = self.episode.env.device_step(DeviceRequest(command=command, expected_state_version=state_version))
        self.episode.accept_primitive(reply)
        if reply.execution_status == "unknown":
            self.episode.env.uncertain = True
        return reply

    def _output(self, reply: DeviceReply, *, complete: bool) -> ToolOutput:
        feedback = reply.feedback
        images, metadata, artifact_error = [], {}, reply.artifact_error
        snapshot = reply.snapshot
        try:
            if self.episode.description.environment.cameras:
                snapshot = self.episode.observation()
                images = snapshot_images(self.episode.env, snapshot, None, mirror=self.episode.artifact_mirror)
                metadata = snapshot_metadata(snapshot, [image.name for image in images], mirror=self.episode.artifact_mirror)
        except Exception as error:
            # Observation transport failure must never replay an acknowledged command.
            artifact_error = f"{type(error).__name__}: {error}"
        return ToolOutput(extra={"state": state_for_model(self.episode.state.model_dump(mode="json")),
            "feedback": feedback, "snapshot_id": None if snapshot is None else snapshot["snapshot_id"],
            "image_cameras": [image.name for image in images], **metadata,
            **({"artifact_error": artifact_error} if artifact_error else {})}, images=images,
            action=ActionOutcome(complete=complete,
                executed="unknown" if self.episode.env.uncertain else "some" if feedback["steps_executed"] else "none",
                stopped=True if reply.feedback.get("stop_confirmed") is True else None))
