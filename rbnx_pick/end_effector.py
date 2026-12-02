"""Tool actions and measured evidence, independent of device and axis names."""

import math
import time


class EndEffector:
    def __init__(self, client, config):
        self.client = client
        self.kind = config.get("end_effector_kind", "gripper")
        if self.kind not in ("gripper", "hand"):
            raise ValueError(
                "INVALID_CONFIG: end_effector_kind must be gripper or hand"
            )
        self.max_age = config.get("tool_feedback_max_age_s", 2.0)
        self.transport = config.get("hand_feedback_transport", "ros2")
        self.gripper_transport = config.get("gripper_feedback_transport", "snapshot")
        self.info = None
        self.last_action = None

    def state(self):
        method = "state_snapshot" if self.kind == "gripper" else "state_joint_snapshot"
        if self.kind == "hand" and self.transport == "ros2":
            state = self.client.hand_state()
        elif self.kind == "gripper" and self.gripper_transport == "ros2":
            measured = self.client.topic_snapshot(
                "gripper", "state", "gripper/msg/GripperState"
            )
            if measured["grasp_state"] not in (1, 2, 3) or measured[
                "motion_state"
            ] not in (1, 2):
                raise ValueError("STALE_FEEDBACK: gripper contact or motion is unknown")
            stamp = measured["stamp"]
            state = {
                "holding": measured["grasp_state"] == 2,
                "moving": measured["motion_state"] == 1,
                "faults": [],
                "sampled_at_unix_s": stamp["sec"] + stamp["nanosec"] / 1e9,
                "opening_width_valid": measured["opening_width_valid"],
                "opening_width_m": measured["opening_width_m"],
            }
        else:
            state = self.client.call(self.kind, method)
        if state.get("faults"):
            raise ValueError(f"DEVICE_FAULT: end effector reports {state['faults']}")
        stamp = state.get("sampled_at_unix_s")
        if (
            not isinstance(stamp, (int, float))
            or not math.isfinite(stamp)
            or not 0 <= time.time() - stamp <= self.max_age
        ):
            raise ValueError("STALE_FEEDBACK: end effector feedback is stale")
        return state

    def require(self, profile):
        if profile["end_effector"]["kind"] != self.kind:
            raise ValueError("MISSING_CAPABILITY: profile and installed tool differ")
        if self.kind == "gripper":
            info = self.client.call("gripper", "info")
            if not (
                info.get("grip_without_expected_object_width_supported")
                or info.get("grip_with_expected_object_width_supported")
            ):
                raise ValueError(
                    "MISSING_CAPABILITY: supported grip request form required"
                )
            self.info = info
            tool = profile["end_effector"]
            if (
                tool.get("use_expected_width", False)
                and not info["grip_with_expected_object_width_supported"]
            ):
                raise ValueError(
                    "MISSING_CAPABILITY: expected-width grip form is unsupported"
                )
            if tool.get("relative_effort", 0) and not info["grip_effort_configurable"]:
                raise ValueError("MISSING_CAPABILITY: relative effort unsupported")
            if tool.get("relative_speed", 0) and not (
                info["grip_speed_configurable"] and info["open_speed_configurable"]
            ):
                raise ValueError("MISSING_CAPABILITY: relative speed unsupported")
        else:
            info = self.client.call("hand", "info")
            self.info = info
            names = {item["name"] for item in info["joints"]}
            for targets in profile["end_effector"]["postures"].values():
                if not set(targets) <= names:
                    raise ValueError(
                        "MISSING_CAPABILITY: configured hand axes absent from hand/info"
                    )
            for field in ("joint_speed_limits", "joint_torque_limits"):
                if not set(profile["end_effector"].get(field, {})) <= names:
                    raise ValueError(
                        "MISSING_CAPABILITY: hand preset contains unknown axes"
                    )
        return self.state()

    def validate_action(self, action):
        if self.kind == "gripper" and self.info["opening_width_range_valid"]:
            width = action.get("estimated_width_m")
            if width is not None and width > self.info["max_opening_width_m"]:
                raise ValueError(
                    "NO_GRASP_CANDIDATE: object exceeds available jaw opening"
                )
        if (
            self.kind == "gripper"
            and not self.info["grip_without_expected_object_width_supported"]
        ):
            width = action.get("estimated_width_m")
            if width is None or not math.isfinite(width) or width < 0:
                raise ValueError(
                    "NO_GRASP_CANDIDATE: gripper requires expected width evidence"
                )
            if (
                self.info["opening_width_range_valid"]
                and not self.info["min_opening_width_m"]
                <= width
                <= self.info["max_opening_width_m"]
            ):
                raise ValueError("NO_GRASP_CANDIDATE: object exceeds supported width")

    def command(self, stage, action, profile):
        if action["kind"] != self.kind:
            raise ValueError(
                "INVALID_PLAN: candidate tool differs from configured tool"
            )
        if self.kind == "gripper":
            tool = profile["end_effector"]
            speed = tool.get("relative_speed", 0.0)
            if stage == "CLOSE":
                effort = tool.get("relative_effort", 0.0)
                if (speed and not self.info["grip_speed_configurable"]) or (
                    effort and not self.info["grip_effort_configurable"]
                ):
                    raise ValueError(
                        "MISSING_CAPABILITY: requested relative grip setting is unsupported"
                    )
                width_required = (
                    tool.get("use_expected_width", False)
                    or not self.info["grip_without_expected_object_width_supported"]
                )
                width = action.get("estimated_width_m")
                if width_required and (
                    width is None or not math.isfinite(width) or width < 0
                ):
                    raise ValueError(
                        "MISSING_CAPABILITY: this gripper requires a measured expected width"
                    )
                result = self.client.call(
                    "gripper",
                    "grip",
                    relative_speed=speed,
                    relative_effort=effort,
                    expected_object_width_valid=width_required,
                    expected_object_width_m=width if width_required else 0.0,
                )
            else:
                if speed and not self.info["open_speed_configurable"]:
                    raise ValueError(
                        "MISSING_CAPABILITY: requested open speed setting is unsupported"
                    )
                result = self.client.call("gripper", "open", relative_speed=speed)
        else:
            if stage == "PRESHAPE":
                for field, method in (
                    ("joint_speed_limits", "set_joint_speed_limits"),
                    ("joint_torque_limits", "set_joint_torque_limits"),
                ):
                    limits = profile["end_effector"].get(field, {})
                    if limits:
                        self.client.call(
                            "hand",
                            method,
                            limits=[
                                {"name": name, "value": value}
                                for name, value in limits.items()
                            ],
                        )
            key = {"PRESHAPE": "preshape", "CLOSE": "close", "RELEASE": "release"}[
                stage
            ]
            posture = action.get(
                "active_posture", action.get(key, profile["end_effector"][key])
            )
            targets = profile["end_effector"]["postures"][posture]
            # Exactly the standard hand/move_joint normalized, named-axis request.
            result = self.client.call(
                "hand",
                "move_joint",
                targets=[
                    {"name": name, "value": value} for name, value in targets.items()
                ],
            )
        self.last_action = stage
        return result

    def holding(self, state, profile):
        if self.kind == "gripper":
            # Adaptive jaws can follow the object while transporting it. Measured
            # holding and jaw motion are independent states in the standard API.
            return state.get("holding") is True
        rule = profile["end_effector"]["holding"]
        measured = {item["name"]: item["value"] for item in state["joints"]}
        if rule["mode"] == "contact":
            forces = state.get("contact_forces_n", {})
            return (
                len(forces) >= rule["minimum_contacts"]
                and sum(
                    float(force) >= rule["minimum_force_n"] for force in forces.values()
                )
                >= rule["minimum_contacts"]
            )
        # Some standard hands only report positions. Require configured obstruction
        # bands after close, never equate command acceptance with a successful grip.
        return not state["moving"] and all(
            name in measured and lower <= measured[name] <= upper
            for name, (lower, upper) in rule["joint_bands"].items()
        )

    def settled(self, state, stage, action, profile):
        if stage == "CLOSE" and action.get("completion") != "reached":
            return not state["moving"] and self.holding(state, profile)
        if self.kind == "gripper":
            stopped = not state["moving"] and state["holding"] is False
            if self.info["opening_width_range_valid"]:
                return (
                    stopped
                    and state.get("opening_width_valid") is True
                    and abs(state["opening_width_m"] - self.info["max_opening_width_m"])
                    <= profile["end_effector"].get("opening_tolerance_m", 0.002)
                )
            return stopped
        key = "preshape" if stage == "PRESHAPE" else "release"
        posture = action.get(
            "active_posture", action.get(key, profile["end_effector"][key])
        )
        targets = profile["end_effector"]["postures"][posture]
        measured = {item["name"]: item["value"] for item in state["joints"]}
        return not state["moving"] and all(
            name in measured
            and abs(measured[name] - value) <= profile["end_effector"]["tolerance"]
            for name, value in targets.items()
        )
