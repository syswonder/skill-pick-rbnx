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
  gripper_feedback_transport: grpc  # grpc / ros2
  hand_feedback_transport: mcp  # mcp / ros2
  tool_feedback_max_age_s: 2.0
  # Execution policy belongs to profiles.<id>.execution, not this binding.
