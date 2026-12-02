# 人可读配置说明；运行时由本包校验。所有路径属于部署。
config:
  # 目标检测服务实例 ID。
  object_detect_for_arm_provider_id: object_detect_for_arm
  # 抓取规划服务实例 ID。
  grasp_planning_provider_id: grasp_planning
  # 运动服务实例 ID。
  arm_manipulation_provider_id: arm_manipulation
  # gripper 或 hand，必须与实际原语及 profile 一致。
  end_effector_kind: gripper
  # 夹爪或灵巧手实例 ID。
  end_effector_provider_id: tool
  # 部署工位 YAML，必须由机器人部署提供；相对部署根目录解析。
  workcell_path: config/manipulation/workcell.yaml
  # 部署抓取 profile YAML；不从包目录寻找机器人私有配置。
  profiles_path: config/manipulation/grasp_profiles.yaml
  # 未传 profile_id 时使用的 profile 名称。
  default_profile_id: tabletop
  # 持久化操作/持物状态文件；必须放部署运行目录，不放包内。
  task_state_path: rbnx-boot/pick/operations.json
  # 别名 -> 工位地点的规范名称；只能指向已配置地点，空字典表示不使用别名。
  # 通过 destinations 只读接口查询，不需要让 Pilot 读取工位文件。
  destination_aliases: {}
  # snapshot 或 ros2，须与原语实际提供的反馈契约一致。
  gripper_feedback_transport: snapshot
  # ros2 或 snapshot；ROS 方式需要宿主已安装 ROS 相关运行库。
  hand_feedback_transport: ros2
  # 允许的末端反馈最大帧龄，秒。
  tool_feedback_max_age_s: 2.0
  # bool，默认 false。仅在 pick 开始且机械臂未使能时，通过运动服务调用可选原语使能一次。
  # 已使能且就绪时跳过准备 RPC 与使能原语；实时预检查仍保留。不清报警、不切控制模式。
  auto_enable_arm: false
  # float，0.1～60 秒，默认 10。使能后的就绪确认预算；底层 RPC 另受传输超时限制。
  arm_enable_timeout_s: 10.0
  # bool，默认 false。pick 成功且撤离后，在同一异步任务内自动放置。
  auto_place: false
  # 开启 auto_place 时必填；必须是工位已有地点或指向已有地点的别名。
  default_place_destination: ''
  # bool，默认 false。pick/自动放置或独立 place 成功后回 named_poses.home。
  # 只开启 auto_home 时，抓取 profile 必须 allow_home_with_object=true，否则在抓取前拒绝。
  auto_home: false
