# robonix.skill.pick

执行检测、选取可行候选、预成形、抓取、验证和撤离，并按部署策略执行放置与回位。技能不计算相机外参或放置路线。

## 依赖与配置

由部署绑定 [检测](https://github.com/syswonder/service-object-detect-for-arm-rbnx)、[候选规划](https://github.com/syswonder/service-grasp-planning-rbnx)、[运动](https://github.com/syswonder/service-arm-manipulation-rbnx) 三个 v2 服务。末端可选 [TG-9801](https://github.com/syswonder/robot-dobot-nova2/tree/main/primitives/tg9801_gripper) 等提供 gripper/info、open、grip 的夹爪，反馈选 grpc（get_state）、ros2（state）；灵巧手使用 hand/info、move_joint、get_state（MCP）和配置手型，或用 ROS 2 state_joint 读取位置，必须定义可验证的持物判据。

tool_feedback_max_age_s 默认 2 秒。夹爪按设备能力和 profile 校验目标宽度。手型可分段闭合，最后一步须为 close；持物依据为接触实测或已标定的关节受阻区间，张开到位但仍持物不能判为释放。新 profile 可用 tool_axis_offset_deg、tool_alignment_confirmed、tool_timeout_s，兼容 jaw_axis_offset_deg、jaw_alignment_confirmed、gripper_timeout_s。与规划服务使用相同文件。

组件版本 `0.3.0`。在机器人部署的 `skill` 中配置实例名、来源和 [config](config.example.yaml)。字段说明见 [config.spec](config.spec)。相对路径从本体根目录解析；独立运行时设置 `ROBONIX_PICK_CONFIG_ROOT`。不把标定、工位、设备地址或密钥放入共享包。

```yaml
- name: pick
  url: https://github.com/syswonder/skill-pick-rbnx
  branch: main
  # config: 参见 config.example.yaml
```

## 构建与调用

安装 Robonix CLI、uv 和 Python 3.11，在仓库根目录运行：

```bash
rbnx validate .
bash scripts/build.sh
```

构建只使用本包文件和已安装的 Robonix SDK。由本体的 `rbnx boot` 管理生命周期。接口见 [CAPABILITY.md](CAPABILITY.md)，机器可读定义见 [capabilities](capabilities)。

例如“抓取苹果”只需调用一次 `pick`。每次新的抓取都用新的 `request_id`；同一编号只用于重传原请求。

## 抓完之后做什么

在本体的 `grasp_profiles.yaml` 中，配置对应方案的 `execution`。以下为节选：

```yaml
profiles:
  tabletop:
    execution:
      auto_place: true
      default_place_destination: bin
      auto_enable_arm: false
      arm_enable_timeout_s: 10.0
```

- 默认 `false`：抓住并抬升后保持夹持，不再移动。需要指定地点时，再单独执行 `place`。独立放置不会回位，空手后可以另调 `home`。
- `true`：必须有有效的默认地点。技能在同一任务内抓取、抬升、放置、确认释放并回位。不要再追加放置或回位。不能靠单次请求覆盖开关。

失败、取消或结果不确定时停止后续动作。查看 `completed_steps` 可以区分“没抓住”和“已经放下，但回位失败”，不能直接重抓。持物时禁止调用 `home`。

### 手动松开后再次抓取或回位

例如关闭自动放置后，依次执行“抓取方块”“张开夹爪”“回到观察位”。即使第二步直接调用了夹爪原语，下一次 `home` 或 `pick` 也会用预检查的实时反馈同步持物记录 `carrying`，不需要重启或删文件。

- 夹爪静止、无故障且反馈有效时，标准 `grasp_state=1` 表示空载，一次新读数即可清除旧记录，无需开口宽度。值为 `2` 时按持物处理；`0`（未知）和 `3`（打滑）会中止操作并保留记录。这里用的是标准状态，不是设备的原始寄存器值。
- 灵巧手没有 `grasp_state`，清除旧记录时按原抓取方案检查释放手型和持物反馈。
- 同步只说明末端当前空载，不能区分手动释放与意外掉落。旧记录保存在任务文件的 `reconciliations` 中，不会把之前的任务改成放置成功。结果未确定时仍需人工核实，不能用回位绕过 `recovery_required`。
- 手动和自动 `place` 都需要本技能的持物记录和实时持物反馈。放置时仍须连续三次确认释放。

`destinations` 提供工位里的规范名称、别名与释放规则。`profile_execution` 列出每个方案的实际执行策略，`automatic_actions` 描述默认方案。先查询再规划，或直接使用已知名称；不需要夹住物体后再读取部署文件。部署可以在 workcell.yaml 中设置 `destination_aliases: {白色盒子: 白盒子}`，别名只能指向实际配置地点，坐标和释放高度仍在工位地点配置中。

`pick` / `place` 的 `profile_id` 可省略，默认空字符串。`pick` 使用部署的 `default_profile_id`；`place` 优先沿用当前持物的抓取 profile，没有记录时使用部署默认配置。`destinations` 同时返回 `default_profile_id` 和 `available_profile_ids`，模型不需要猜名称或读取配置文件。兼容传入 `"default"`：不存在同名真实 profile 时解析为部署默认配置；如果真实配置了名为 `default` 的 profile，则优先使用该配置。其他未知名称仍报错，并列出可用名称；不会自动切换策略执行。

例如普通抓取只需传 `{"object_description":"土豆","request_id":"<新的 UUID>"}`。需要指定其他策略时，先从 `destinations` 查询可用 ID，再显式传 `profile_id`。解析后的真实 ID 会传给下层规划服务，服务无需实现默认名称别名。

异步响应顶层新增 `run_id/state/detail`；保留 `ok/message/result_json` 和内部 `operation_id`。status/cancel 同时兼容新 `run_id` 和旧 `operation_id`，省略两者取最近操作。子契约共用相同 MCP 工具和 run_id 路由，避免同名工具重复注册。OUTCOME_UNKNOWN 在 Executor 层映射为 FAILED，原始未知状态保留在 result_json 中。初始请求拒绝会返回 MCP 错误，防止误查询旧任务。

## 按需自动使能

在所选方案的 execution 中配置 `auto_enable_arm: true`，可令 pick 在未使能时自动准备机械臂；公共包默认 false。`arm_enable_timeout_s` 默认 10 秒。

每次只读取实时预检查状态：已使能且就绪时不调用 ensure_ready，也不调用使能原语；未使能且静止无故障时，调用运动服务 ensure_ready，最多下发一次使能，随后根据实测反馈确认 ready/静止。不能清报警、上电、退出拖动或切 TCP 模式；不满足条件就结束，不重试使能。该策略只作用于 pick 开头，不会在中途掉使能时重新开启，也不自动影响 place/home。

开启自动使能且设备未使能时，技能调用运动服务 `ensure_ready`。标准机械臂通过 `arm/info` 声明 `enable_policy` 和 `enable` 能力，运动服务调用 `robonix/primitive/arm/enable` 并读取实测状态。已使能或不需要使能的设备不重复下发命令。

取消使能阶段后不会继续抓取，也不会自动失能；已送出的使能可能完成。无法确认结果时报告 OUTCOME_UNKNOWN，先检查实物与反馈。相同 request_id 不会重新使能或执行。

## 命名位回位与服务配套升级

部署必须同时更新 skill-pick 和 service-arm-manipulation；如果运动服务未声明 `named_motion_constraints_supported: true`，技能在命名位移动前明确拒绝，避免旧服务静默忽略净空要求。

观察位、手动 home 和自动 home 共用运动服务的 `move_to_named`。技能传入由 profile 确定的净空高度、净空速度、朝下要求与 minimum_motion_check；不再自行拿命名位 TCP 终点求解，也不按 TCP 接近就跳过关节构型回位。

命名位只填写示教的 `joints_rad`，可选 `joint_names`。从低位空手返回时，运动服务会根据实测位置判断是否需要先直线抬升。原生后端确认抬升完成后再走关节运动，模型后端规划到关节目标的轨迹。`motion_phase` 可区分抬升和关节回位。抬升失败不会继续回位。

原生控制器仍只报告 endpoint_only；完整模型后端才报告 sampled_collision。不能通过放宽检查等级把未建模的工具/工位当成已验证避障。

```bash
PYTHONPATH="$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types" \
  rbnx-build/venv/bin/python -m unittest discover -s tests -v
```
