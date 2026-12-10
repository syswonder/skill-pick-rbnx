# Pick / place / home

## 默认调用规则 / Default invocation

普通“抓取X”/“pick X”必须沿用部署默认流程：省略 completion_mode（默认 configured），也省略 profile_id。用户没有提到放置或归位，不等于要求只持物；不要因此选择 manual。默认动作未知时，先调用 destinations，读取 invocation_policy 和 automatic_actions。任务成功标准必须包含启用的自动放置/回位，不能在刚夹住时提前结束。

For a plain grasp request, omit completion_mode and follow deployment policy. manual is ONLY for explicit user overrides: hold-only/no-place/no-return, a different destination, or a user-requested custom sequence. Do not invent a custom sequence merely to justify manual. Call this skill directly rather than reconstructing its perception/planning/motion workflow. Query destinations when the policy is unknown.

| User intent | Call pattern |
| --- | --- |
| 抓取土豆 / Pick the potato | pick(object_description, request_id), with both optional selectors omitted; enabled automatic actions are part of task completion |
| 按默认流程抓取，或放到部署默认地点（包括其别名） | One configured pick if requested followups match deployment policy; no extra place/home |
| 只抓住，不放下，不回位 | pick(completion_mode=manual) |
| 抓取后放到其他地点 | sequence(pick(manual), place(requested destination)); place normally keeps configured auto-home |
| 抓取并放到指定地点，但不要归位 | sequence(pick(manual), place(manual)) |
| 抓住后持物回准备位 | sequence(pick(manual), home), subject to configured carrying permission |

Hardware-independent asynchronous tasks. Supply a unique request_id; reuse it only for identical retransmission. Executor automatically waits for terminal completion of pick/place/home; acceptance alone is never arrival or successful holding.

Read automatic_actions from destinations when deployment defaults are unknown. With completion_mode=configured (the optional parameter's default), pick applies configured auto_place/default_place_destination and auto_home inside ONE operation. Do not append place/home steps that have already been handled automatically. A plain request to pick uses these deployment defaults.

profile_id is optional: omit it or pass an empty string for the deployment default on pick. On place, omission retains the held object's pick profile, falling back to the deployment default. Do not invent profile names. destinations exposes default_profile_id and available_profile_ids without reading files or moving hardware. For compatibility, the literal "default" selects the deployment default only when no actual profile has that name; an explicitly configured profile named "default" takes precedence. Other unknown names are rejected with the available IDs.

Explicit user restrictions override the defaults: for "only pick and hold, no placing or return", call pick with completion_mode=manual. For a different explicit destination or a custom sequence, use ONE RTDL sequence with pick(completion_mode=manual) then place at that destination. place with configured mode may automatically home; use manual if the user requests no return or if an explicit home step follows. For carrying home without release, sequence pick(manual) then home. Resolve destinations before starting; do not manually poll or browse files between actions. Any failure/cancellation/unknown outcome stops the remaining steps.

- pick(object_description, request_id, profile_id="", completion_mode="configured"): observe/detect/plan, execute configured path/tool actions, verify and retreat; then apply optional automatic placement/home. manual suppresses both automatic actions.
- place(destination, pose_json, request_id, profile_id="", completion_mode="configured"): exactly one destination or explicit SI pose; requires confirmed holding. Optionally auto_home after release; manual suppresses it. Named locations carry release rules; visual destinations require an explicit configured height policy.
- home(request_id, pose_name): move to a configured named pose, no implicit tool action. Holding an object requires profile.allow_home_with_object=true and a tracked successful pick, stationary end-effector feedback and a fresh hold confirmation. HOME_WITH_OBJECT_DISABLED specifically means configuration forbids carrying home; it does not mean the tool was measured moving.
- destinations(): read invocation_policy (recommended options and configured pick/place steps), default_profile_id, available_profile_ids, destination names, aliases, release rules and automatic_actions without motion. Use a listed name or alias directly as place.destination.
- status(run_id), cancel(run_id): diagnostic/manual access, also accepting legacy operation_id. Omit both for the latest operation; conflicting IDs are rejected. Executor handles ordinary polling and plan cancellation automatically.

The initial response exposes run_id (equal to operation_id) at the top level. Each action registers `<action>/status` and `<action>/cancel`. Top-level state uses Executor's enum: QUEUED maps to PENDING, CANCELING to RUNNING, and OUTCOME_UNKNOWN to FAILED with explicit detail. The unchanged result_json preserves the exact task state/history/result, including OUTCOME_UNKNOWN. Unknown IDs fail closed. A rejected initial request is an MCP error, never a successful acceptance of the previous operation.

Stop a sequence on FAILED, CANCELED or OUTCOME_UNKNOWN. Before a separate place, manual pick must report result.holding=CONFIRMED. A pick that automatically placed reports holding=RELEASED, released=true and auto_place_completed=true; never issue another place for it. auto_home_completed and final_pose describe the actual final state. completed_steps on the operation preserves pick/place/home results even if a later step fails; inspect it to report partial completion and do not automatically retry or release. One request_id/run_id covers the entire configured workflow, including cancellation.

release_evidence is persisted immediately after measured release, before optional placement retreat. If retreat fails, the place step may be incomplete while release_evidence.released=true still proves release; do not repeat placement or pick based only on the overall failure.

auto_place and auto_home default false in the shared package. Enabling auto_place requires default_place_destination to resolve to a configured workcell location; automatic placement never guesses a location. If only auto_home is enabled, the selected grasp profile must allow_home_with_object=true; otherwise pick fails before enabling/gripping. auto_home after a successful release does not require carrying permission. All readiness, measured holding, stationary tool, path and stop checks remain in force.

Profiles select planar/RGB-D localization, geometric or fixed-pose planning, arbitrary configured approach/retreat segments, gripper or hand postures, feedback and optional vision verification, and bounded recovery. Hardware capabilities and model checks must satisfy the selected profile. Use only installed profiles and configured destination names; do not invent coordinates, depths, frame transforms, hand axes, force measurements or collision guarantees.

A new user-authorized physical task needs a new UUID request_id. Reuse a request_id only for retransmission of the identical original request. replayed=true and HISTORICAL_RESULT mean no new task or motion occurred; report the original result as historical. Never bypass idempotency or automatically retry a failed physical action.

## Optional automatic arm enabling

`auto_enable_arm` defaults to false. When true, pick uses fresh inspection: an already enabled/ready/stationary/fault-free arm skips both the preparation RPC and the enable primitive. A disabled arm may be enabled once through arm_manipulation.ensure_ready, only when stationary and fault-free. This happens before observation/motion, outside the recovery loop. Do not ask for a separate enable confirmation when the deployment has opted into this policy. Do not clear alarms, power on, leave drag mode, switch controller modes, or retry enabling automatically. Mid-task disable still terminates the task.

`arm_enable_timeout_s` defaults to 10 s (0.1..60). `ENABLE` history and arm_enable_attempted report this phase. Unknown acknowledgement/feedback yields OUTCOME_UNKNOWN; cancellation does not automatically disable an arm. Each genuinely new user request needs a new request_id.

## Named motion and coordinated upgrade

Observe, explicit home and automatic home all delegate named-target interpretation,
clearance planning and measured joint/pose arrival to arm_manipulation. The motion
service must advertise named_motion_constraints_supported=true via inspect; update
both packages together (main contains the fix; the old v0.2.0 tag does not).

A named target with joints_rad uses measured joint arrival even when its Cartesian
IK is singular. A required Cartesian clearance remains checked and executed first.
The skill does not rebuild or bypass this route. Motion status phase is exposed as
motion_phase in task status. Failed/unknown motion or unconfirmed stop prevents
following segments. The native backend remains endpoint_only, not collision checked.
