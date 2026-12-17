# Pick / place / home

每次新的用户任务（包括“再抓一次”）先调用一次 `destinations()`。将当次返回的 `request_ids.pick` 原样作为抓取的 `request_id`；独立放置、回位分别使用 `request_ids.place`、`request_ids.home`。不要自行编写物品名加序号的编号，也不要沿用上一轮的编号。相同请求的重传必须保留原编号。

`REQUEST_ID_CONFLICT` 表示编号已被不同参数的任务使用，本次没有启动新动作。冲突与使能状态无关，不得因此使能或自动重试。诊断旧任务用错误中给出的 `run_id`；空编号只查最近一条任务，不一定与冲突有关。

普通“抓取苹果”只调用一次 `pick`，省略 `profile_id`。先用 `destinations()` 读取 `profile_execution` 中所选方案的策略。`automatic_actions` 及 `invocation_policy` 仅描述默认方案。不得拆开重做技能负责的检测、规划、抓取和验证流程。

| 所选方案的 `execution.auto_place` | 一次 pick 成功意味着什么 |
|---|---|
| false | 已抓住、撤离并抬升，持物停住。`result.holding=CONFIRMED`。 |
| true | 已抓取、抬升、在 `default_place_destination` 释放，空手回位。`result.holding=RELEASED`。不要追加 place 或 home。 |

不能在单次调用中覆盖此开关。开启时，用户明确要求只持物、放到其他地点或不回位，必须先说明冲突并停下，不能先抓。关闭时可在同一个 sequence 中执行 pick、指定地点的 place、按需 home，由 Executor 等待每一步成功。不要在步骤间插入轮询或重复请求。

用户单独张开夹爪后，新请求的 `pick` 或 `home` 会在预检查时依据实时空载反馈同步旧持物记录。不要仅凭上一任务的持物结果拒绝新请求，也不要主动松爪、删除记录或将空载报告为放置成功。未知、打滑或需要人工恢复时停止。手动和自动 `place` 均要求有持物记录且实测仍在持物。

- `pick(object_description, request_id, profile_id="")`: use the deployed pick sequence. A plain pick request never overrides the deployment policy.
- `place(destination, pose_json, request_id, profile_id="")`: confirmed hold required. Supply exactly one configured destination or explicit SI pose. Release, verify, optionally retreat. No implicit return.
- `home(request_id, pose_name)`: empty stationary tool only. No implicit release.
- `destinations()`: read the policy, locations, aliases, default_profile_id and available_profile_ids without movement. Omit profile_id for deployment defaults; place uses the held object's profile when available.
- `status(run_id)` and `cancel(run_id)`: diagnostics, also accepting operation_id. Unknown or conflicting IDs are rejected. Do not report success on acceptance. Use completed_steps and result_json to distinguish a successful release from a failed return. A failed, canceled or indeterminate operation blocks subsequent steps.

Profiles select planar/RGB-D localization, geometric or fixed-pose planning, arbitrary configured approach/retreat segments, gripper or hand postures, feedback and optional vision verification, and bounded recovery. Hardware capabilities and model checks must satisfy the selected profile. Use only installed profiles and configured destination names; do not invent coordinates, depths, frame transforms, hand axes, force measurements or collision guarantees.

A new user-authorized physical task needs a new UUID request_id. Reuse a request_id only for retransmission of the identical original request. replayed=true and HISTORICAL_RESULT mean no new task or motion occurred; report the original result as historical. Never bypass idempotency or automatically retry a failed physical action.

## Optional automatic arm enabling

`profiles.<id>.execution.auto_enable_arm` in grasp_profiles.yaml defaults to false. When true, pick uses fresh inspection: an already enabled/ready/stationary/fault-free arm skips both the preparation RPC and the enable primitive. A disabled arm may be enabled once through arm_manipulation.ensure_ready, only when stationary and fault-free. This happens before observation/motion, outside the recovery loop. Do not ask for a separate enable confirmation when the deployment has opted into this policy. Do not clear alarms, power on, leave drag mode, switch controller modes, or retry enabling automatically. Mid-task disable still terminates the task.

`arm_enable_timeout_s` defaults to 10 s (0.1..60). `ENABLE` history and arm_enable_attempted report this phase. Unknown acknowledgement/feedback yields OUTCOME_UNKNOWN; cancellation does not automatically disable an arm. Each genuinely new user request needs a new request_id.

## Named motion and coordinated upgrade

Observe, explicit home and automatic home all delegate named-target interpretation,
clearance planning and measured joint arrival to arm_manipulation. The motion
service must advertise named_motion_constraints_supported=true via inspect; update
both packages together.

Every named target requires joints_rad and uses measured joint arrival even when its Cartesian
IK is singular. A required Cartesian clearance remains checked and executed first.
The skill does not rebuild or bypass this route. Motion status phase is exposed as
motion_phase in task status. Failed/unknown motion or unconfirmed stop prevents
following segments. The native backend remains endpoint_only, not collision checked.
