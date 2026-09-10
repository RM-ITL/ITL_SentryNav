# 锁住 laserMapping 对 Set_init 失败返回值的消费语义。
# 单测能证明 Set_init 返回 false，但若调用方忽略它，系统仍会用恒等姿态继续输出假 odom；
# 因此这里直接检查控制流契约：归一化前验证，失败 Reset + continue。

if(NOT DEFINED POINT_LIO_SOURCE_DIR)
  message(FATAL_ERROR "POINT_LIO_SOURCE_DIR 未提供")
endif()

file(READ "${POINT_LIO_SOURCE_DIR}/src/laserMapping.cpp" SOURCE)

string(FIND "${SOURCE}" "-p_imu->mean_acc / p_imu->mean_acc.norm()" UNSAFE_NORMALIZE)
if(NOT UNSAFE_NORMALIZE EQUAL -1)
  message(FATAL_ERROR "仍在验证前直接归一化 mean_acc，零加速度会先产生 NaN")
endif()

foreach(REQUIRED
    "Set_init_from_mean_acc"
    "if (!init_ok)"
    "p_imu->Reset();"
    "feats_undistort->clear();"
    "不会提交状态、建图或发布 odom")
  string(FIND "${SOURCE}" "${REQUIRED}" POS)
  if(POS EQUAL -1)
    message(FATAL_ERROR "缺失 fail-closed 初始化契约片段: ${REQUIRED}")
  endif()
endforeach()

# `continue` 必须位于失败块内，而不是失败后继续给 kf 写 rot。截取 if (!init_ok)
# 到下一段正常提交之间做局部检查。
string(FIND "${SOURCE}" "if (!init_ok)" FAIL_BEGIN)
string(FIND "${SOURCE}" "kf_input.x_.rot = rot_init;" COMMIT_BEGIN)
if(FAIL_BEGIN EQUAL -1 OR COMMIT_BEGIN EQUAL -1 OR NOT FAIL_BEGIN LESS COMMIT_BEGIN)
  message(FATAL_ERROR "初始化失败块与正常状态提交顺序异常")
endif()
string(SUBSTRING "${SOURCE}" ${FAIL_BEGIN} 500 FAIL_BLOCK)
string(FIND "${FAIL_BLOCK}" "continue;" CONTINUE_POS)
if(CONTINUE_POS EQUAL -1)
  message(FATAL_ERROR "初始化失败后没有 continue，仍可能进入建图/发布路径")
endif()
