"""Asynchronous, capability-checked pick/place interpreter; no device-specific code."""

from collections import OrderedDict
from copy import deepcopy
import json
import threading
import time
from uuid import uuid4
import numpy as np
from scipy.spatial.transform import Rotation

from .scene import Profiles, Workcell, bounded, downward, near, path, pose_at
from .end_effector import EndEffector
from .contracts import validate_candidate, segments

ACTIVE = {"QUEUED", "RUNNING", "CANCELING"}


class Canceled(Exception):
    pass


class OutcomeUnknown(Exception):
    pass


class PickTasks:
    def __init__(self, config, client):
        self.client = client
        self.workcell = Workcell(config)
        self.base_workcell = self.workcell
        self.destination_aliases = config.get("destination_aliases", {})
        if not isinstance(self.destination_aliases, dict) or any(
            not isinstance(alias, str) or not alias.strip()
            or not isinstance(name, str) or name not in self.workcell.destinations
            or (alias in self.workcell.destinations and alias != name)
            for alias, name in self.destination_aliases.items()
        ):
            raise ValueError("INVALID_CONFIG: destination_aliases must map aliases to configured destinations")
        self.profiles = Profiles(config, self.workcell)
        self.tool = EndEffector(client, config)
        self.auto_place = config.get("auto_place", False)
        self.auto_home = config.get("auto_home", False)
        for name in ("auto_place", "auto_home"):
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"INVALID_CONFIG: {name} must be boolean")
        destination = config.get("default_place_destination", "")
        if not isinstance(destination, str):
            raise ValueError("INVALID_CONFIG: default_place_destination must be a string")
        self.default_place_destination = self.destination_aliases.get(destination.strip(), destination.strip())
        if self.auto_place and self.default_place_destination not in self.workcell.destinations:
            raise ValueError("INVALID_CONFIG: auto_place needs a configured default_place_destination")
        if self.auto_home:
            self.workcell.named_pose("home")
        self.auto_enable_arm = config.get("auto_enable_arm", False)
        if type(self.auto_enable_arm) is not bool:
            raise ValueError("INVALID_CONFIG: auto_enable_arm must be boolean")
        self.arm_enable_timeout = bounded(
            config.get("arm_enable_timeout_s", 10.0), 0.1, 60, "arm_enable_timeout_s"
        )
        self.active_profile = None
        self.file = path(config["task_state_path"])
        self.file.parent.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.operations = OrderedDict()
        self.carrying = None
        self.worker = None
        if self.file.exists():
            data = json.loads(self.file.read_text())
            self.operations.update(
                (op["operation_id"], op) for op in data["operations"]
            )
            self.carrying = data["carrying"]
            for op in self.operations.values():
                if op["state"] in ACTIVE:
                    op.update(
                        state="OUTCOME_UNKNOWN",
                        error={
                            "code": "PROVIDER_RESTART",
                            "message": "Check live arm and gripper state before creating a new operation",
                        },
                    )
                    self.carrying = None
        self._save()

    def _save(self):
        temp = self.file.with_suffix(".tmp")
        temp.write_text(
            json.dumps(
                {
                    "operations": list(self.operations.values()),
                    "carrying": self.carrying,
                },
                ensure_ascii=False,
                allow_nan=False,
            )
        )
        temp.replace(self.file)

    def _update(self, op, **fields):
        with self.lock:
            op.update(fields, updated_at=time.time())
            self._save()

    def status(self, operation_id):
        with self.lock:
            key = operation_id or next(reversed(self.operations), "")
            if not key:
                return {"state": "IDLE", "carrying": self.carrying}
            op = self.operations.get(key)
            if op is None:
                return {
                    "operation_id": key,
                    "state": "OUTCOME_UNKNOWN",
                    "error": {"code": "UNKNOWN_OPERATION"},
                }
            return deepcopy(op)

    def destinations(self):
        """Expose deployment-owned names before a composed plan starts."""
        return {
            "frame_id": self.base_workcell.frame,
            "default_profile_id": self.profiles.default,
            "available_profile_ids": sorted(self.profiles.profiles),
            "invocation_policy": {
                "recommended_pick_options": {"completion_mode": "configured", "profile_id": ""},
                "manual_requires_explicit_user_override": True,
                "configured_pick_steps": ["pick"]
                + (["place"] if self.auto_place else [])
                + (["home"] if self.auto_home else []),
                "configured_place_steps": ["place"] + (["home"] if self.auto_home else []),
            },
            "automatic_actions": {
                "auto_place": self.auto_place,
                "default_place_destination": self.default_place_destination,
                "auto_home": self.auto_home,
            },
            "destinations": [
                {
                    "name": name,
                    "aliases": [alias for alias, target in self.destination_aliases.items() if target == name],
                    "release_rule": deepcopy(rule),
                }
                for name, rule in self.base_workcell.destinations.items()
            ],
        }

    def cancel(self, operation_id):
        with self.lock:
            status = self.status(operation_id)
            if status["state"] in ACTIVE:
                op = self.operations[status["operation_id"]]
                self._update(op, state="CANCELING")
            return self.status(operation_id)

    def shutdown(self):
        self.cancel("")
        if self.worker and self.worker.is_alive():
            self.worker.join(timeout=4)

    def submit(self, kind, request_id, params):
        if kind in ("pick", "place"):
            params = {**params, "completion_mode": self._completion_mode(params.get("completion_mode", ""))}
        if len(request_id) > 128:
            raise ValueError("request_id must be at most 128 characters")
        with self.lock:
            for previous in reversed(self.operations.values()):
                if request_id and previous["request_id"] == request_id:
                    previous_params = dict(previous["params"])
                    if previous["kind"] in ("pick", "place"):
                        previous_params.setdefault("completion_mode", "configured")
                    if previous["kind"] != kind or previous_params != params:
                        raise ValueError("REQUEST_ID_CONFLICT")
                    return {"accepted": True, "replayed": True, **deepcopy(previous)}
            # Terminal state is committed only after execution/stop handling.
            # A finished worker may still be returning for a few instructions;
            # this must not reject the next Executor sequence step as BUSY.
            if any(previous["state"] in ACTIVE for previous in self.operations.values()):
                raise ValueError("BUSY: an operation is already running")
            key = uuid4().hex
            op = {
                "operation_id": key,
                "request_id": request_id,
                "kind": kind,
                "params": params,
                "state": "QUEUED",
                "stage": "PRECHECK",
                "motion_operation_id": "",
                "updated_at": time.time(),
            }
            self.operations[key] = op
            self._save()
            self.worker = threading.Thread(target=self._run, args=(op,), daemon=True)
            self.worker.start()
            return {"accepted": True, "replayed": False, **deepcopy(op)}

    def _check_cancel(self, op):
        if op["state"] == "CANCELING":
            raise Canceled()

    def _stage(self, op, value):
        with self.lock:
            self._check_cancel(op)
            history = op.setdefault("history", [])
            history.append({"stage": value, "stamp": time.time()})
            self._update(op, stage=value)

    def _run(self, op):
        try:
            with self.lock:
                self._check_cancel(op)
                self._update(op, state="RUNNING")
            result = getattr(self, f"_{op['kind']}")(op, **op["params"])
            with self.lock:
                self._check_cancel(op)
                self._update(op, state="SUCCEEDED", stage="COMPLETE", result=result)
        except Canceled:
            self._update(op, state="CANCELED")
        except OutcomeUnknown as error:
            self._update(
                op,
                state="OUTCOME_UNKNOWN",
                error={"code": "OUTCOME_UNKNOWN", "message": str(error)},
            )
        except Exception as error:
            message = str(error)
            code = message.partition(":")[0]
            self._update(
                op,
                state="FAILED",
                error={
                    "code": code if code.isupper() else "TASK_FAILED",
                    "message": message,
                },
            )

    def _arm_ready(self):
        state = self.client.call("motion", "inspect")
        if not state["available"]:
            raise ValueError("MISSING_CAPABILITY: motion backend is unavailable")
        if not state["ready"] or not state["enabled"]:
            raise ValueError(
                f"DEVICE_NOT_READY: enable the arm and verify stationary feedback {state['faults']}"
            )
        return state["pose"]

    def _prepare_arm_for_pick(self, op):
        if not self.auto_enable_arm:
            return self._arm_ready()
        self._check_cancel(op)
        state = self.client.call("motion", "inspect")
        if not state["available"]:
            raise ValueError("MISSING_CAPABILITY: motion backend is unavailable")
        if state["faults"] or not state["stationary"]:
            raise ValueError("DEVICE_NOT_READY: arm must be stationary and fault-free")
        if state["enabled"]:
            if not state["ready"]:
                raise ValueError("DEVICE_NOT_READY: enabled arm is not ready")
            self._update(op, arm_enable_attempted=False)
            return state["pose"]
        self._stage(op, "ENABLE")
        try:
            self._check_cancel(op)
            result = self.client.exchange(
                "motion",
                "ensure_ready",
                {"auto_enable": True, "timeout_s": self.arm_enable_timeout},
            )
        except Exception as error:
            if str(error).startswith("ENABLE_OUTCOME_UNKNOWN:"):
                raise OutcomeUnknown(str(error)) from error
            raise
        self._check_cancel(op)
        if (
            not (result["enabled"] and result["ready"] and result["stationary"])
            or result["faults"]
        ):
            raise ValueError("DEVICE_NOT_READY: arm readiness was not confirmed")
        self._update(op, arm_enable_attempted=result["enable_attempted"])
        return result["pose"]

    def _tool_state(self):
        return self.tool.state()

    def _require_tool(self):
        return self.tool.require(self.active_profile)

    def _verify_hold(self):
        state = self._tool_state()
        if not self.tool.holding(state, self.active_profile):
            self.carrying = None
            raise ValueError(
                "HOLD_NOT_CONFIRMED: end effector no longer confirms a stable hold"
            )
        return state

    def _check_poses(self, *poses):
        return self._check_segments(
            [{"pose": value, "path": "free"} for value in poses]
        )

    def _check_segments(self, values):
        response = self.client.exchange(
            "motion",
            "plan_motion",
            {"poses": [item["pose"] for item in values], "segments": values},
        )
        level = response["check_level"]
        if (
            self.active_profile["minimum_motion_check"] == "sampled_collision"
            and level != "sampled_collision"
        ):
            raise ValueError(
                "MISSING_CAPABILITY: profile requires collision-checked paths"
            )
        return level

    def _stop_arm(self):
        try:
            if self.client.call("motion", "stop")["stopped"]:
                return
        except Exception as error:
            raise OutcomeUnknown(f"STOP_UNCONFIRMED: {error}") from error
        raise OutcomeUnknown("STOP_UNCONFIRMED: verify the physical arm")

    def _move(
        self, op, stage, target, speed, *, path_type="linear", name="", holding=False, named_constraints=None
    ):
        self._stage(op, stage)
        if holding:
            self._verify_hold()
        method = "move_to_named" if name else "move_to_pose"
        payload = (
            {"speed_scale": speed, "pose_name": name}
            if name
            else {
                "speed_scale": speed,
                "pose": target,
                "path": path_type,
            }
        )
        if name and named_constraints:
            payload.update(named_constraints)
        with self.lock:
            self._check_cancel(op)
            # The task remains cancelable while the driver acknowledges the command.
            self._update(op, motion_operation_id="")
        try:
            response = self.client.exchange("motion", method, payload)
            key = response["operation_id"]
            self._update(op, motion_operation_id=key)
            deadline = time.monotonic() + self.workcell.timeout
            while time.monotonic() < deadline:
                self._check_cancel(op)
                result = self.client.exchange("motion", "status", {"operation_id": key})
                if "phase" in result:
                    self._update(op, motion_phase=result["phase"])
                if result["state"] == "SUCCEEDED":
                    self._check_cancel(op)
                    return result["pose"]
                if result["state"] not in ("PENDING", "RUNNING"):
                    if "diagnostics" in result:
                        self._update(op, motion_diagnostics=result["diagnostics"])
                    code = result.get("error_code", result["state"])
                    raise RuntimeError(f"{code}: {result['message']}")
                if holding:
                    self._verify_hold()
                time.sleep(0.12)
            raise RuntimeError("Motion completion timed out")
        except Exception:
            self._stop_arm()
            raise

    def _tool_action(self, op, stage, *, holding, timeout):
        if stage == "CLOSE" and self.tool.kind == "hand":
            values = self.active_profile["end_effector"]["close_sequence"]
            for index, posture in enumerate(values):
                action = {
                    **self.action,
                    "active_posture": posture,
                    "completion": "holding" if index == len(values) - 1 else "reached",
                }
                result = self._tool_action_once(
                    op, stage, holding=holding, timeout=timeout, action=action
                )
            return result
        return self._tool_action_once(
            op, stage, holding=holding, timeout=timeout, action=self.action
        )

    def _tool_action_once(self, op, stage, *, holding, timeout, action):
        self._stage(op, stage)
        with self.lock:
            self._check_cancel(op)
            if stage == "RELEASE":
                self.carrying = None
                self._save()
        try:
            self.tool.command(stage, action, self.active_profile)
            deadline = time.monotonic() + timeout
            stable = 0
            while time.monotonic() < deadline:
                state = self._tool_state()
                if self.tool.settled(state, stage, action, self.active_profile):
                    stable += 1
                    if stable >= 3:
                        return {
                            "holding": holding,
                            "source": f"{self.tool.kind}_feedback",
                            "sampled_at_unix_s": state["sampled_at_unix_s"],
                        }
                else:
                    stable = 0
                time.sleep(0.12)
        except Exception as error:
            raise OutcomeUnknown(
                f"Tool command {stage} was issued and its final outcome requires inspection: {error}"
            ) from error
        code = "HOLD_NOT_CONFIRMED" if holding else "RELEASE_NOT_CONFIRMED"
        if state["moving"] or op["state"] == "CANCELING":
            raise OutcomeUnknown(f"{code}: gripper command may still be active")
        raise ValueError(f"{code}: feedback did not confirm {stage}")

    def _go_named(self, op, stage, current, name, profile):
        # Geometry/target semantics and the complete named route belong to motion.
        info = self.client.call("motion", "inspect")
        if info.get("named_motion_constraints_supported") is not True:
            raise ValueError("MISSING_CAPABILITY: update arm_manipulation for joint-aware named motion and clearance constraints")
        constraints = {"minimum_motion_check": profile["minimum_motion_check"]}
        if profile["approach"]["mode"] != "direction":
            constraints["clearance"] = {
                "height_m": self.profiles.hover_z(profile),
                "speed_scale": profile["vertical_speed_scale"],
                "require_downward_tool": profile["require_downward_tool"],
                "vertical_tolerance_deg": profile["vertical_tolerance_deg"],
            }
        return self._move(
            op, stage, None, profile["speed_scale"], name=name,
            holding=bool(self.carrying), named_constraints=constraints,
        )

    @staticmethod
    def _completion_mode(value):
        if not isinstance(value, str) or value not in ("", "configured", "manual"):
            raise ValueError("INVALID_ARGUMENT: completion_mode must be configured or manual")
        return value or "configured"

    def _completed_step(self, op, name, result):
        with self.lock:
            completed = {**op.get("completed_steps", {}), name: deepcopy(result)}
            self._update(op, completed_steps=completed)

    def _automatic_home(self, op, profile_id):
        self._stage(op, "AUTO_HOME")
        self._update(op, phase="HOME")
        result = self._home(op, "home", profile_id=profile_id)
        self._completed_step(op, "home", result)
        return result

    def _pick(self, op, object_description, profile_id, completion_mode="configured"):
        mode = self._completion_mode(completion_mode)
        key, profile = self.profiles.get(profile_id)
        place = mode == "configured" and self.auto_place
        home = mode == "configured" and self.auto_home
        # Reject an impossible configured workflow before enabling or gripping.
        if home and not place and profile["allow_home_with_object"] is not True:
            raise ValueError("HOME_WITH_OBJECT_DISABLED: auto_home without auto_place requires allow_home_with_object=true")
        self._update(op, phase="PICK", automatic_actions={
            "auto_place": place,
            "default_place_destination": self.default_place_destination if place else "",
            "auto_home": home,
        })
        picked = self._pick_only(op, object_description, key)
        self._completed_step(op, "pick", picked)
        result = {**picked, "pick_result": deepcopy(picked), "completion_mode": mode,
                  "auto_place_completed": False, "auto_home_completed": False}
        # Follow-up failures never enter the pick recovery loop or repeat grip.
        if place:
            self._stage(op, "AUTO_PLACE")
            placed = self._place(op, self.default_place_destination, key, "", completion_mode="manual")
            result.update(holding="RELEASED", released=True, destination=placed["destination"],
                          evidence=placed["evidence"], final_pose=placed["final_pose"],
                          place_result=placed, auto_place_completed=True)
        if home:
            homed = self._automatic_home(op, key)
            result.update(home_result=homed, final_pose=homed["final_pose"], auto_home_completed=True)
        return result

    def _pick_only(self, op, object_description, profile_id):
        key, profile = self.profiles.get(profile_id)
        self.active_profile = profile
        self.workcell = self.base_workcell.calibrated(profile)
        gripper = self._require_tool()
        if self.tool.holding(gripper, profile) or gripper["moving"]:
            raise ValueError("DEVICE_NOT_READY: gripper occupied or still moving")
        self.carrying = None
        self._prepare_arm_for_pick(op)
        for attempt in range(1, profile["recovery"]["max_attempts"] + 1):
            self._update(op, attempt=attempt)
            try:
                return self._pick_attempt(op, object_description, key, profile)
            except ValueError as error:
                code = str(error).partition(":")[0]
                if (
                    attempt >= profile["recovery"]["max_attempts"]
                    or code not in profile["recovery"]["retry_on"]
                ):
                    raise
                state = self.tool.state()
                if state["moving"] or self.tool.holding(state, profile):
                    raise ValueError(
                        "RECOVERY_BLOCKED: tool is occupied or not settled"
                    ) from error
                if getattr(self, "candidate", None):
                    # A failed close exits along the already validated corridor
                    # before observation or opening for another attempt.
                    for segment in segments(self.candidate, "retreat"):
                        self._move(
                            op,
                            "RECOVERY_RETREAT",
                            segment["pose"],
                            profile["vertical_speed_scale"],
                            path_type=segment["path"],
                        )
                self._update(op, last_retry_reason=str(error))

    def _pick_attempt(self, op, object_description, key, profile):
        self.candidate = None
        detected = None
        observations = profile.get("observation_poses", [profile["observation_pose"]])
        for index, name in enumerate(observations):
            self._stage(op, "OBSERVE")
            if name:
                self._go_named(op, "OBSERVE", self._arm_ready(), name, profile)
            self._stage(op, "DETECT")
            try:
                detected = self.client.exchange(
                    "detector",
                    "detect",
                    {
                        "object_description": object_description,
                        "not_before": time.time(),
                        "require_3d": profile["localization"] == "rgbd",
                        "calibration": profile.get("calibration", "default"),
                    },
                )
                break
            except Exception as error:
                if (
                    "TARGET_NOT_FOUND" not in str(error)
                    or index == len(observations) - 1
                ):
                    raise
        if detected is None:
            raise ValueError("TARGET_NOT_FOUND: no valid observation")
        self._stage(op, "PLAN")
        request = {**detected, "profile_id": key}
        request["end_effector"] = {"kind": self.tool.kind, "metadata": self.tool.info}
        candidates = self.client.exchange("planner", "plan", request)["candidates"]
        rejected = []
        candidate = None
        for item in candidates:
            validate_candidate(item, self.workcell, detected["observation"])
            if item["calibration_id"] != self.workcell.calibration_id:
                raise ValueError(
                    "CALIBRATION_MISMATCH: skill and planner calibrations differ"
                )
            if item["end_effector_action"]["kind"] != self.tool.kind:
                raise ValueError("MISSING_CAPABILITY: candidate end effector mismatch")
            try:
                self.tool.validate_action(item["end_effector_action"])
                level = self._check_segments(
                    [
                        {"pose": item["pregrasp_pose"], "path": "free"},
                        *segments(item, "approach"),
                        *segments(item, "retreat"),
                    ]
                )
            except Exception as error:
                if not any(
                    code in str(error)
                    for code in (
                        "PATH_UNREACHABLE",
                        "COLLISION_RISK",
                        "NO_IK",
                        "NO_GRASP_CANDIDATE",
                    )
                ):
                    raise
                rejected.append(
                    {"candidate_id": item["candidate_id"], "reason": str(error)}
                )
                continue
            candidate = item
            break
        self._update(op, rejected_candidates=rejected)
        if candidate is None:
            raise ValueError(
                "NO_GRASP_CANDIDATE: no candidate has a feasible complete path"
            )
        self.candidate = candidate
        self.action = candidate["end_effector_action"]
        above, grasp = candidate["pregrasp_pose"], candidate["grasp_pose"]
        self._update(
            op,
            candidate_id=candidate["candidate_id"],
            calibration_id=candidate["calibration_id"],
            observation_id=candidate["observation_id"],
            check_level=level,
            strategy=candidate["strategy"],
            grasp_pose=grasp,
            approach_direction=candidate["approach_direction"],
        )
        evidence, final = None, self._arm_ready()
        for stage in profile["flow"]:
            if stage == "PRESHAPE":
                self._tool_action(
                    op, stage, holding=False, timeout=profile["gripper_timeout_s"]
                )
            elif stage == "PREGRASP":
                final = self._move(
                    op, stage, above, profile["speed_scale"], path_type="free"
                )
            elif stage in ("APPROACH", "RETREAT"):
                if stage == "APPROACH" and time.time() > candidate["valid_until"]:
                    raise ValueError("STALE_OBSERVATION: plan expired before approach")
                for segment in segments(candidate, stage.lower()):
                    final = self._move(
                        op,
                        stage,
                        segment["pose"],
                        profile["vertical_speed_scale"],
                        path_type=segment["path"],
                        holding=stage == "RETREAT",
                    )
            elif stage == "CLOSE":
                evidence = self._tool_action(
                    op, stage, holding=True, timeout=profile["gripper_timeout_s"]
                )
                self.carrying = {
                    "object_description": object_description,
                    "pick_operation_id": op["operation_id"],
                    "profile_id": key,
                    "action": self.action,
                }
                self._save()
            elif stage == "VERIFY":
                self._stage(op, stage)
                self._verify_hold()
                if profile["verification"]["mode"] == "feedback_and_vision":
                    # Configure the visible object center relative to the TCP;
                    # camera viewpoint/occlusion failures never become success.
                    expected = np.asarray(final["position_m"]) + Rotation.from_quat(
                        final["quaternion_xyzw"]
                    ).apply(
                        profile["verification"].get("object_center_tool_m", [0, 0, 0])
                    )
                    visual = self.client.exchange(
                        "detector",
                        "verify",
                        {
                            "object_description": object_description,
                            "expected_position_m": expected.tolist(),
                            "tolerance_m": profile["verification"].get(
                                "tolerance_m", 0.04
                            ),
                            "calibration": profile.get("calibration", "default"),
                        },
                    )
                    self._update(op, visual_evidence=visual)
                    if not visual["verified"]:
                        raise ValueError(
                            "VISUAL_VERIFICATION_FAILED: held object not confirmed in image"
                        )
        return {"holding": "CONFIRMED", "evidence": evidence, "final_pose": final}

    def _place(self, op, destination, profile_id, pose_json, completion_mode="configured"):
        mode = self._completion_mode(completion_mode)
        key, _ = self.profiles.get(profile_id or (self.carrying or {}).get("profile_id", ""))
        self._check_cancel(op)
        self._update(op, phase="PLACE")
        if op["kind"] == "place":
            self._update(op, automatic_actions={"auto_place": False, "auto_home": mode == "configured" and self.auto_home})
        placed = self._place_only(op, destination, key, pose_json)
        self._completed_step(op, "place", placed)
        result = {**placed, "completion_mode": mode, "auto_home_completed": False}
        if mode == "configured" and self.auto_home:
            homed = self._automatic_home(op, key)
            result.update(home_result=homed, final_pose=homed["final_pose"], auto_home_completed=True)
        return result

    def _place_only(self, op, destination, profile_id, pose_json):
        destination = self.destination_aliases.get(destination, destination)
        _, profile = self.profiles.get(
            profile_id or (self.carrying or {}).get("profile_id", "")
        )
        self.active_profile = profile
        self.workcell = self.base_workcell.calibrated(profile)
        self.action = (self.carrying or {}).get("action", {"kind": self.tool.kind})
        current = self._arm_ready()
        if not self.carrying:
            raise ValueError(
                "HOLD_NOT_CONFIRMED: place requires an object from a successful pick"
            )
        self._require_tool()
        self._verify_hold()
        if destination and destination not in self.workcell.destinations:
            if (
                "placement" not in profile
                or "release_offset_m" not in profile["placement"]
            ):
                raise ValueError(
                    "INVALID_CONFIG: visual placement needs placement.release_offset_m"
                )
            self._stage(op, "DETECT_DESTINATION")
            detected = self.client.exchange(
                "detector",
                "detect",
                {
                    "object_description": destination,
                    "not_before": time.time(),
                    "require_3d": profile["localization"] == "rgbd",
                    "calibration": profile.get("calibration", "default"),
                },
            )
            planned = self.client.exchange(
                "planner",
                "plan_place",
                {
                    **detected,
                    "profile_id": profile_id or self.carrying["profile_id"],
                    "orientation_xyzw": current["quaternion_xyzw"],
                },
            )
            pose_json = json.dumps(planned["release_pose"])
        if (
            profile["localization"] == "rgbd"
            or profile["approach"]["mode"] == "direction"
        ):
            return self._place_depth(op, current, destination, pose_json, profile)
        if profile["require_downward_tool"] and not downward(
            current, profile["vertical_tolerance_deg"]
        ):
            raise ValueError(
                "PATH_UNREACHABLE: carried object requires a vertical tool for this profile"
            )
        release = (
            self.workcell.validate_pose(json.loads(pose_json))
            if pose_json
            else self.workcell.release_pose(destination, current)
        )
        if release["position_m"][2] < self.workcell.grasp_z:
            raise ValueError(
                "PATH_UNREACHABLE: release pose is below the taught grasp height"
            )
        if profile["require_downward_tool"] and not downward(
            release, profile["vertical_tolerance_deg"]
        ):
            raise ValueError(
                "PATH_UNREACHABLE: release pose must keep the tool vertical"
            )
        height = max(
            self.profiles.hover_z(profile),
            release["position_m"][2],
            current["position_m"][2],
        )
        raised, transit = pose_at(current, z=height), pose_at(release, z=height)
        level = self._check_poses(raised, transit, release)
        self._update(op, check_level=level)
        for stage, target in (
            ("LIFT", raised),
            ("TRANSFER", transit),
            ("DESCEND_TO_RELEASE", release),
        ):
            if not near(current, target, self.workcell.distance, self.workcell.angle):
                speed = (
                    profile["speed_scale"]
                    if stage == "TRANSFER"
                    else profile["vertical_speed_scale"]
                )
                current = self._move(op, stage, target, speed, holding=True)
        self._verify_hold()
        evidence = self._tool_action(
            op, "RELEASE", holding=False, timeout=profile["gripper_timeout_s"]
        )
        self._update(op, release_evidence={
            "released": True, "destination": destination,
            "evidence": evidence, "pose": current,
        })
        if profile["release_retreat"] and not near(
            current, transit, self.workcell.distance, self.workcell.angle
        ):
            current = self._move(
                op, "RETREAT", transit, profile["vertical_speed_scale"]
            )
        return {
            "released": True,
            "destination": destination,
            "evidence": evidence,
            "final_pose": current,
        }

    def _place_depth(self, op, current, destination, pose_json, profile):
        release = (
            self.workcell.validate_pose(json.loads(pose_json))
            if pose_json
            else self.workcell.release_pose(destination, current)
        )
        approach = np.asarray(
            profile.get("placement", {}).get(
                "approach_direction_base",
                Rotation.from_quat(release["quaternion_xyzw"]).apply([0, 0, 1]),
            )
        )
        above = dict(
            release,
            position_m=(
                np.asarray(release["position_m"])
                - approach
                * profile.get("placement_approach_m", profile["approach_height_m"])
            ).tolist(),
        )
        height = max(
            current["position_m"][2],
            above["position_m"][2],
            self.profiles.hover_z(profile),
        )
        raised, transit = pose_at(current, z=height), pose_at(above, z=height)
        level = self._check_segments(
            [
                {"pose": value, "path": route}
                for value, route in (
                    (raised, "linear"),
                    (transit, "free"),
                    (above, "linear"),
                    (release, "linear"),
                )
            ]
        )
        self._update(op, check_level=level)
        for stage, target, path_type in (
            ("LIFT", raised, "linear"),
            ("TRANSFER", transit, "free"),
            ("PREPLACE", above, "linear"),
            ("DESCEND_TO_RELEASE", release, "linear"),
        ):
            if not near(current, target, self.workcell.distance, self.workcell.angle):
                speed = (
                    profile["speed_scale"]
                    if stage == "TRANSFER"
                    else profile["vertical_speed_scale"]
                )
                current = self._move(
                    op, stage, target, speed, path_type=path_type, holding=True
                )
        self._verify_hold()
        evidence = self._tool_action(
            op, "RELEASE", holding=False, timeout=profile["gripper_timeout_s"]
        )
        self._update(op, release_evidence={
            "released": True, "destination": destination,
            "evidence": evidence, "pose": current,
        })
        if profile["release_retreat"]:
            current = self._move(op, "RETREAT", above, profile["vertical_speed_scale"])
        return {
            "released": True,
            "destination": destination,
            "evidence": evidence,
            "final_pose": current,
        }

    def _home(self, op, pose_name, profile_id=""):
        _, profile = self.profiles.get(profile_id or (self.carrying or {}).get("profile_id", ""))
        self.active_profile = profile
        self.workcell = self.base_workcell.calibrated(profile)
        current = self._arm_ready()
        jaw = self._tool_state()
        holding = self.tool.holding(jaw, profile)
        if jaw["moving"]:
            raise ValueError(
                "DEVICE_NOT_READY: end effector is moving; home requires stationary feedback"
            )
        if holding and profile["allow_home_with_object"] is not True:
            raise ValueError(
                "HOME_WITH_OBJECT_DISABLED: the grasp profile sets allow_home_with_object=false"
            )
        if holding and not self.carrying:
            raise ValueError(
                "HOLD_NOT_CONFIRMED: live holding has no tracked successful pick; inspect the load before home"
            )
        if self.carrying:
            self._verify_hold()
        final = self._go_named(op, "HOME", current, pose_name or "home", profile)
        return {"final_pose": final, "holding": holding}
