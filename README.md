# robonix.skill.pick

通用抓取与放置技能，版本 0.2.0。编排检测、候选规划、运动、末端动作和反馈验证，提供 Executor 自动等待的异步 pick/place/home，以及状态、取消和只读地点查询。

## 独立发布与构建

**本目录就是完整包根目录，可以单独复制到新仓库提交。** 无父目录 lib、公共脚本、源码软链接或其他三个包的 Python 导入依赖。调用其他服务/原语只走 Atlas 契约。

```bash
cd <本包目录>
rbnx validate .
rbnx build -p .
```

需要 Robonix CLI/系统组件、`rbnx path robonix-api` 可用、uv 和 Python 3.11。依赖只装入本包 `rbnx-build/venv`；入口和构建脚本都在本包。独立构建不需要连接机器人、相机或 VLM。

源码仓库：https://github.com/syswonder/skill-pick-rbnx 。部署时通过 `url` 与 `branch: v0.2.0` 引用，开发时可改用 `path`；设置组件 config 后再由 `rbnx boot` 管理生命周期。配置示例见 [config.example.yaml](config.example.yaml)，逐字段说明见 [config.spec](config.spec)，调用语义见 [CAPABILITY.md](CAPABILITY.md)。

## 目录

```text
package_manifest.yaml       包元数据、入口、能力与依赖
capabilities/               本包声明的接口及 IDL
rbnx_pick/              本包实现及私有工具模块
scripts/build.sh            独立构建
scripts/start.sh            独立入口
requirements.txt            Python 运行/构建依赖
config.spec                 配置字段说明
config.example.yaml         不含设备私有数据的示例
LICENSE                     MIT
```

## 运行边界

公共包默认抓取完成后撤离并保持夹持，不自动回 home；部署显式开启 auto_place/auto_home 后按配置执行后续动作。place 需要已确认持物；取消、视觉复核失败或未知结果不会自动松开。request_id 只用于同一请求的重传：每次用户明确发起的新任务生成新 UUID。replayed=true 表示返回历史结果，没有重新执行，不能描述成刚刚运动失败。灵巧手关节名、手型、反馈判据由部署配置提供，手型到位不等于抓住物体。

工位配置需要提供 frame_id、标定文件、示教准备位、命名地点、工作区、速度上限及到位容差。标定、URDF、TCP、准备位、手型和实际设备参数由机器人部署仓库保存。本包不包含实机 SDK、私有标定、模型权重、凭据或运行记录。距离为米、机械臂关节为弧度、灵巧手按标准 hand 契约使用归一化值 [0,1]、四元数为 xyzw；旧平面标定文件中的 mm 字段在读取时转换。

## 接口

- `robonix/skill/pick/pick`（MCP）
- `robonix/skill/pick/place`（MCP）
- `robonix/skill/pick/home`（MCP）
- `robonix/skill/pick/status`（MCP）
- `robonix/skill/pick/cancel`（MCP）
- `robonix/skill/pick/destinations`（MCP，只读）
- `robonix/skill/pick/{pick,place,home}/{status,cancel}`（MCP，Executor 内部使用）

新增复合 JSON 契约仍是本地草案；登记社区前应与核心统一接口版本。相同 pick 命名空间的不同实现不应在同一部署中混用。

## 连续抓取与放置

普通“抓取某物”始终省略 `completion_mode`，使用 `configured` 执行部署策略；未提放置或归位不代表只持物。公共包默认关闭自动后续动作，部署可显式开启；实际行为从 `destinations.automatic_actions` 读取，不能用共享包的初始值代替部署值。开启后，一次 pick 就完成配置的后续动作，任务成功标准应包含这些动作。

用户明确指定与默认不同的放置地点时，Pilot 一次规划 `sequence(pick(manual), place(指定地点))`；指定地点与部署默认一致（包括其别名）且后续要求一致时，仍用一次 configured pick。只有明确要求只持物、禁用后续动作或自定义流程时使用 manual，不要为了拆分流程自行发明用户限制。Executor 自动等待，业务 RTDL 不插入 status 轮询或等待下一轮模型推理。失败、取消及结果未知均阻断后续步骤。

`destinations` 提供工位里的规范名称、别名与释放规则。先查询再规划，或直接使用已知名称；不需要夹住物体后再读取部署文件。部署可以在 skill.config 中设置 `destination_aliases: {白色盒子: 白盒子}`，别名只能指向实际配置地点，坐标和释放高度仍在工位地点配置中。

它还提供 `invocation_policy`：`recommended_pick_options` 给出推荐可选参数，`configured_pick_steps` / `configured_place_steps` 按当前开关列出流程步骤（只是策略，不是完成证据），`manual_requires_explicit_user_override` 明确 manual 需要用户覆盖默认行为的意图。工具摘要和参数说明都包含同一规则，避免只在长文档末尾解释。

`pick` / `place` 的 `profile_id` 可省略，默认空字符串。`pick` 使用部署的 `default_profile_id`；`place` 优先沿用当前持物的抓取 profile，没有记录时使用部署默认配置。`destinations` 同时返回 `default_profile_id` 和 `available_profile_ids`，模型不需要猜名称或读取配置文件。兼容传入 `"default"`：不存在同名真实 profile 时解析为部署默认配置；如果真实配置了名为 `default` 的 profile，则优先使用该配置。其他未知名称仍报错，并列出可用名称；不会自动切换策略执行。

例如普通抓取只需传 `{"object_description":"土豆","request_id":"<新的 UUID>"}`。需要指定其他策略时，先从 `destinations` 查询可用 ID，再显式传 `profile_id`。解析后的真实 ID 会传给下层规划服务，服务无需实现默认名称别名。

异步响应顶层新增 `run_id/state/detail`；保留 `ok/message/result_json` 和内部 `operation_id`。status/cancel 同时兼容新 `run_id` 和旧 `operation_id`，省略两者取最近操作。子契约共用相同 MCP 工具和 run_id 路由，避免同名工具重复注册。OUTCOME_UNKNOWN 在 Executor 层映射为 FAILED，原始未知状态保留在 result_json 中。初始请求拒绝会返回 MCP 错误，防止误查询旧任务。

当前核心 Executor 的轮询周期固定为 2 秒，连续步骤仍有轮询检测、持物检查和运动规划耗时；本包不修改核心或减少实测验证。后续可在核心把轮询间隔配置化。

## 配置自动放置与回位

在部署的 skill.config 中设置：

```yaml
auto_place: true
default_place_destination: bin   # 必须存在于工位地点配置中，也可用已配置别名
auto_home: true
```

两开关默认 false。只开 auto_place 时，pick 在确认抓取并撤离后放到默认地点；两者都开则放置成功后回工位 named_poses.home。只开 auto_home 时，pick 持物回位，所选抓取 profile 必须 allow_home_with_object=true，否则在抓取前拒绝。独立 place 成功后也按 auto_home 回位；失败或取消不继续后续动作。整个流程是同一异步任务，不递归提交任务，也不会因放置失败重抓。

pick/place 新增可选 completion_mode（省略或 configured 使用上述策略，manual 抑制自动后续动作），兼容旧调用省略该字段。只抓不放、不回位用 pick(manual)。显式放到另一个地点用 sequence(pick(manual), place(destination=..., completion_mode=configured))；若还显式追加 home，则 place 也用 manual，避免重复归位。自定义组合仍由 Pilot 规划。

自动放置完成后 result.holding=RELEASED，auto_place_completed=true；自动回位完成后 auto_home_completed=true，final_pose 是最终位置。原始抓取结果在 pick_result，操作 completed_steps 持久化各成功步骤；后续失败仍能查到已抓住/已释放等事实，不能因整体失败重复抓取。destinations 同时返回 automatic_actions，供 Pilot 了解部署策略。

## 按需自动使能

在部署的 pick.config 中配置 `auto_enable_arm: true`，可令 pick 在未使能时自动准备机械臂；公共包默认 false。`arm_enable_timeout_s` 默认 10 秒。

每次只读取实时预检查状态：已使能且就绪时不调用 ensure_ready，也不调用使能原语；未使能且静止无故障时，调用运动服务 ensure_ready，最多下发一次使能，随后根据实测反馈确认 ready/静止。不能清报警、上电、退出拖动或切 TCP 模式；不满足条件就结束，不重试使能。该策略只作用于 pick 开头，不会在中途掉使能时重新开启，也不自动影响 place/home。

依赖是可选的：开启此选项且设备未使能时，需要运动服务实现 ensure_ready；它绑定的 arm 原语需声明 ensure_enabled=true 并提供 `robonix/primitive/arm/ensure_enabled`。当前这是本项目的可选扩展，不是核心现有 arm 契约。关闭选项或设备已使能时，无需该扩展；换机械臂只需适配原语和配置，技能没有型号判断或 SDK 依赖。

取消使能阶段后不会继续抓取，也不会自动失能；已送出的使能可能完成。无法确认结果时报告 OUTCOME_UNKNOWN，先检查实物与反馈。相同 request_id 不会重新使能或执行。

## main 分支：命名位回位与服务配套升级

本次改动位于 main，旧 v0.2.0 标签保持不变。部署必须同时更新 skill-pick 和 service-arm-manipulation；如果运动服务未声明 `named_motion_constraints_supported: true`，技能在命名位移动前明确拒绝，避免旧服务静默忽略净空要求。

观察位、手动 home 和自动 home 共用运动服务的 `move_to_named`。技能传入由 profile 确定的净空高度、净空速度、朝下要求与 minimum_motion_check；不再自行拿命名位 TCP 终点求解，也不按 TCP 接近就跳过关节构型回位。

服务将正常笛卡尔抬升和关节回位作为同一操作执行：抬升点仍需可达，包含 joints_rad 的命名终点按关节目标检查/执行/确认，不因该终点逆解失败被阻断。原有 `home: ready` / `observe: ready` 且示教文件含关节角的配置可直接使用；独立条目可按运动服务文档设置 motion_mode。

配置 auto_place+auto_home 后仍在同一 pick 操作内部完成放置与回位；手动 home 使用相同规则。子运动 status 的 phase 记录为技能状态中的 motion_phase，便于区分 CLEARANCE 与 NAMED_JOINTS。取消、停止、持物和故障检查保留；不可达的抬升不会自动改走未知关节路径。

原生控制器仍只报告 endpoint_only；完整模型后端才报告 sampled_collision。不能通过放宽检查等级把未建模的工具/工位当成已验证避障。

```bash
PYTHONPATH="$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types" \
  rbnx-build/venv/bin/python -m unittest discover -s tests -v
```
