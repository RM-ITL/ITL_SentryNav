function(expect_point_lio_startup_rejected case_name expected_message)
  execute_process(
    COMMAND "${POINT_LIO_EXECUTABLE}" ${ARGN}
    RESULT_VARIABLE point_lio_result
    OUTPUT_VARIABLE point_lio_stdout
    ERROR_VARIABLE point_lio_stderr
    TIMEOUT 5
  )

  set(point_lio_output "${point_lio_stdout}\n${point_lio_stderr}")

  if(NOT point_lio_result EQUAL 1)
    message(
      FATAL_ERROR
      "Point-LIO 拒绝 ${case_name} 时退出码应为 1，实际为 ${point_lio_result}：\n${point_lio_output}"
    )
  endif()

  if(NOT point_lio_output MATCHES "${expected_message}")
    message(
      FATAL_ERROR
      "Point-LIO 未输出 ${case_name} 的预期参数校验错误 [${expected_message}]：\n${point_lio_output}"
    )
  endif()

  if(point_lio_output MATCHES "Segmentation fault")
    message(
      FATAL_ERROR
      "Point-LIO 在拒绝 ${case_name} 后发生了段错误：\n${point_lio_output}"
    )
  endif()
endfunction()

set(obstacle_geometry_args
  --ros-args -p "obstacle_cloud.enabled:=true"
  -p "mapping.gravity:=[0.0,0.0,-9.81]"
  -p "mapping.gravity_init:=[0.0,0.0,-9.81]"
  -p "mapping.extrinsic_T:=[0.0,0.0,0.0]"
  -p "mapping.extrinsic_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]"
  -p "mapping.extrinsic_est_en:=false")
foreach(unsupported IN ITEMS "use_imu_as_input:=true" "common.cut_frame:=true"
    "common.con_frame:=true" "mapping.imu_en:=false" "preprocess.lidar_type:=2")
  expect_point_lio_startup_rejected("unsupported fine-cloud combination ${unsupported}"
    "obstacle_cloud supports MID360" ${obstacle_geometry_args} -p "${unsupported}")
endforeach()

expect_point_lio_startup_rejected(
  "未知 MID360 质量规则"
  "preprocess.mid360_tag_filter 必须是 legacy、reject_adhesion 或 strict"
  --ros-args -p "preprocess.mid360_tag_filter:=typo"
)

expect_point_lio_startup_rejected(
  "自车圆柱类型错误"
  "preprocess.self_filter_cylinders 必须是数值数组"
  --ros-args -p "preprocess.self_filter_enable:=true"
  -p "preprocess.self_filter_cylinders:=invalid"
)

set(valid_self_filter_geometry_args
  --ros-args -p "preprocess.self_filter_enable:=true"
  -p "mapping.gravity:=[0.0,0.0,-9.81]"
  -p "mapping.gravity_init:=[0.0,0.0,-9.81]"
  -p "mapping.extrinsic_T:=[0.0,0.0,0.0]"
  -p "mapping.extrinsic_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]"
)
expect_point_lio_startup_rejected(
  "启用自车过滤但没有几何范围"
  "boxes 或 cylinders 至少一个非空"
  ${valid_self_filter_geometry_args}
)
expect_point_lio_startup_rejected(
  "自车圆柱半径为零"
  "cylinders 要求 radius > 0 且 min_z < max_z"
  ${valid_self_filter_geometry_args}
  -p "preprocess.self_filter_cylinders:=[0.0,0.0,0.0,0.310,0.520]"
)

foreach(
  point_lio_parameter
  IN ITEMS
    mapping.satu_acc
    mapping.satu_gyro
    mapping.acc_norm
)
  expect_point_lio_startup_rejected(
    "${point_lio_parameter}=0.0"
    "${point_lio_parameter} 必须是有限正数"
    --ros-args -p "${point_lio_parameter}:=0.0"
  )
endforeach()

expect_point_lio_startup_rejected(
  "缺少 mapping.gravity"
  "mapping.gravity 必须恰好包含 3 个有限数"
)

expect_point_lio_startup_rejected(
  "mapping.gravity 为零向量"
  "mapping.gravity 模长必须非零"
  --ros-args -p "mapping.gravity:=[0.0,0.0,0.0]"
)

expect_point_lio_startup_rejected(
  "mapping.gravity_init 为零向量"
  "mapping.gravity_init 模长必须非零"
  --ros-args
  -p "mapping.gravity:=[0.0,0.0,-9.81]"
  -p "mapping.gravity_init:=[0.0,0.0,0.0]"
)

expect_point_lio_startup_rejected(
  "mapping.gravity_init 长度错误"
  "mapping.gravity_init 必须恰好包含 3 个有限数"
  --ros-args
  -p "mapping.gravity:=[0.0,0.0,-9.81]"
  -p "mapping.gravity_init:=[0.0,-9.81]"
)

expect_point_lio_startup_rejected(
  "mapping.extrinsic_T 长度错误"
  "mapping.extrinsic_T 必须恰好包含 3 个有限数"
  --ros-args
  -p "mapping.gravity:=[0.0,0.0,-9.81]"
  -p "mapping.gravity_init:=[0.0,0.0,-9.81]"
  -p "mapping.extrinsic_T:=[0.0,0.0]"
)

expect_point_lio_startup_rejected(
  "mapping.extrinsic_R 长度错误"
  "mapping.extrinsic_R 必须恰好包含 9 个有限数"
  --ros-args
  -p "mapping.gravity:=[0.0,0.0,-9.81]"
  -p "mapping.gravity_init:=[0.0,0.0,-9.81]"
  -p "mapping.extrinsic_T:=[0.0,0.0,0.0]"
  -p "mapping.extrinsic_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0]"
)

expect_point_lio_startup_rejected(
  "启用 prior PCD 但缺少 init_pose"
  "prior_pcd.init_pose 必须恰好包含 3 个有限数"
  --ros-args
  -p "prior_pcd.enable:=true"
  -p "mapping.gravity:=[0.0,0.0,-9.81]"
  -p "mapping.gravity_init:=[0.0,0.0,-9.81]"
  -p "mapping.extrinsic_T:=[0.0,0.0,0.0]"
  -p "mapping.extrinsic_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]"
)

expect_point_lio_startup_rejected(
  "debug.satu_acc_axis_override 长度错误"
  "逐轴 satu_acc 覆盖必须恰好包含三个值"
  --ros-args -p "debug.satu_acc_axis_override:=[30,600]"
)
