"""A direct tool command can change the load between two skill requests."""

import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

from rbnx_pick.tasks import OutcomeUnknown, PickTasks


class CarryingSyncTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.journal = Path(folder.name) / "operations.json"
        self.held = dict(handle_id="block", profile_id="bench", tool_id="tool",
                         evidence=dict(sampled_at_unix_s=time.time() - 5))
        self.journal.write_text(json.dumps(dict(operations=[], carrying=self.held)))
        self.client = Mock()
        self.client.call.return_value = dict(
            opening_width_range_valid=False, grip_without_expected_object_width_supported=True
        )
        self.feedback()
        self.profile = dict(end_effector=dict(kind="gripper"), recovery=dict(max_attempts=1))
        self.op = dict(state="RUNNING", operation_id="next")

    def feedback(self, grasp=1, motion=2, *, age=0, faults=()):
        sec, ns = divmod(time.time_ns() - age * 10**9, 10**9)
        self.client.gripper_state.return_value = dict(
            faults=list(faults), state=dict(
                grasp_state=grasp, motion_state=motion, stamp=dict(sec=sec, nanosec=ns),
                opening_width_valid=False, opening_width_m=0.,
            ),
        )

    def start(self, kind="gripper"):
        config = dict(task_state_path=str(self.journal), profiles_path=__file__,
                      end_effector_provider_id="tool", end_effector_kind=kind)
        with patch("rbnx_pick.tasks.Workcell") as cell, patch("rbnx_pick.tasks.Profiles") as profiles:
            cell.return_value.config = {}
            cell.return_value.revision = "workcell"
            profiles.return_value.get.return_value = ("bench", self.profile)
            tasks = PickTasks(config, self.client)
        tasks._arm_ready = Mock(return_value={})
        tasks._go_named = Mock(return_value={})
        tasks._prepare_arm_for_pick = Mock()
        tasks._pick_attempt = Mock(return_value={})
        return tasks

    def test_home_after_external_open_persists_empty_without_command_or_width(self):
        tasks = self.start()
        result = tasks._home(self.op, "observe")
        self.assertFalse(result["holding"])
        self.client.gripper_state.assert_called_once_with()
        self.client.call.assert_not_called()
        tasks._go_named.assert_called_once()
        self.assertNotIn("release_evidence", self.op)
        restarted = self.start()
        self.assertIsNone(restarted.carrying)
        self.assertEqual(restarted.reconciliations[0]["previous_handle"], self.held)
        self.assertEqual(restarted.reconciliations[0]["source"], "empty_tool_feedback")

    def test_pick_accepts_not_holding_even_at_partial_opening(self):
        tasks = self.start()
        self.client.gripper_state.return_value["state"].update(
            opening_width_valid=True, opening_width_m=.025)
        self.client.call.return_value.update(opening_width_range_valid=True,
                                             min_opening_width_m=0., max_opening_width_m=.08)
        tasks._pick_only(self.op, "new block", "")
        self.client.gripper_state.assert_called_once_with()
        tasks._prepare_arm_for_pick.assert_called_once()
        tasks._pick_attempt.assert_called_once()
        self.assertIsNone(tasks.carrying)

    def test_unusable_or_occupied_feedback_keeps_handle_and_blocks_motion(self):
        for feedback, error in [
            (dict(grasp=0), "STALE_FEEDBACK"), (dict(grasp=3), "GRASP_SLIPPING"),
            (dict(grasp=2), "HOME_WITH_OBJECT_DISABLED"), (dict(motion=1), "DEVICE_NOT_READY"),
            (dict(age=10), "STALE_FEEDBACK"), (dict(faults=["fault"]), "DEVICE_FAULT"),
        ]:
            with self.subTest(feedback=feedback):
                self.feedback(**feedback)
                tasks = self.start()
                with self.assertRaisesRegex(ValueError, error):
                    tasks._home(self.op, "home")
                with self.assertRaises(ValueError):
                    tasks._pick_only(self.op, "block", "")
                tasks._go_named.assert_not_called()
                tasks._prepare_arm_for_pick.assert_not_called()
                self.assertEqual(tasks.carrying, self.held)
                self.assertFalse(tasks.reconciliations)

    def test_place_needs_both_a_record_and_a_live_hold(self):
        tasks = self.start()
        with self.assertRaisesRegex(OutcomeUnknown, "HOLD_NOT_CONFIRMED"):
            tasks._place_only(self.op, "bin", "bench", "")
        self.assertEqual(tasks.carrying, self.held)
        tasks.carrying = None
        self.feedback(grasp=2)
        with self.assertRaisesRegex(ValueError, "HOLD_NOT_CONFIRMED"):
            tasks._place_only(self.op, "bin", "bench", "")
        self.client.exchange.assert_not_called()

    def test_empty_feedback_must_be_newer_than_the_grip(self):
        tasks = self.start()
        tasks.carrying["evidence"]["sampled_at_unix_s"] = time.time()
        self.feedback(age=1)
        with self.assertRaisesRegex(ValueError, "STALE_FEEDBACK"):
            tasks._pick_only(self.op, "block", "")
        tasks._prepare_arm_for_pick.assert_not_called()
        self.assertIsNotNone(tasks.carrying)

    def test_empty_feedback_from_another_tool_does_not_clear_the_record(self):
        tasks = self.start()
        tasks.tool_id = "other-tool"
        with self.assertRaisesRegex(ValueError, "TOOL_CHANGED"):
            tasks._home(self.op, "home")
        tasks._go_named.assert_not_called()
        self.assertEqual(tasks.carrying, self.held)

    def test_recovery_required_is_not_a_stale_handle(self):
        tasks = self.start()
        tasks.recovery_required = True
        with self.assertRaisesRegex(ValueError, "RECOVERY_REQUIRED"):
            tasks.submit("home", "new", {"pose_name": "home"})
        self.client.gripper_state.assert_not_called()
        self.assertEqual(tasks.carrying, self.held)

    def test_hand_needs_release_posture_not_just_absence_of_grip(self):
        self.profile["end_effector"] = dict(
            kind="hand", release="open", postures={"open": {"finger": 0.}}, tolerance=.05,
            holding=dict(mode="joint_bands", joint_bands={"finger": [.5, .8]}),
        )
        tasks = self.start("hand")
        tasks.carrying["action"] = {"kind": "hand", "release": "open"}
        finger = dict(name="finger", value=.9)
        self.client.call.return_value = dict(
            state=dict(joints=[finger]), moving=False, faults=[], sampled_at_unix_s=time.time(),
            contact_forces_valid=False, contacts=[],
        )
        with self.assertRaisesRegex(ValueError, "RECOVERY_REQUIRED"):
            tasks._home(self.op, "home")
        tasks._go_named.assert_not_called()
        finger["value"] = 0.
        tasks._home(self.op, "home")
        self.assertIsNone(tasks.carrying)
