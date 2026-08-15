foreach(
  point_lio_parameter
  IN ITEMS
    mapping.satu_acc
    mapping.satu_gyro
    mapping.acc_norm
)
  execute_process(
    COMMAND
      "${POINT_LIO_EXECUTABLE}"
      --ros-args
      -p
      "${point_lio_parameter}:=0.0"
    RESULT_VARIABLE point_lio_result
    OUTPUT_VARIABLE point_lio_stdout
    ERROR_VARIABLE point_lio_stderr
  )

  set(point_lio_output "${point_lio_stdout}\n${point_lio_stderr}")

  if(NOT point_lio_result EQUAL 1)
    message(
      FATAL_ERROR
      "Point-LIO 拒绝 ${point_lio_parameter}=0.0 时退出码应为 1，实际为 ${point_lio_result}"
    )
  endif()

  if(NOT point_lio_output MATCHES "${point_lio_parameter} 必须是有限正数")
    message(
      FATAL_ERROR
      "Point-LIO 未输出 ${point_lio_parameter} 的预期参数校验错误：\n${point_lio_output}"
    )
  endif()

  if(point_lio_output MATCHES "Segmentation fault")
    message(
      FATAL_ERROR
      "Point-LIO 在拒绝 ${point_lio_parameter} 后发生了段错误：\n${point_lio_output}"
    )
  endif()
endforeach()
