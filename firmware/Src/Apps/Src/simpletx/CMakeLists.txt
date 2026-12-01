add_library(simpletx STATIC simpletx.c task_simpletx.c)
if(MY_BOARD STREQUAL "DWM3001CDK")
  target_sources(simpletx PRIVATE accel_probe.c)
  target_compile_definitions(simpletx PRIVATE SIMPLETX_ACCEL_PROBE=1)
endif()
target_include_directories(
  simpletx PRIVATE ${PROJECT_BASE}/Src/UWB ./ ../../Inc ../common ${MY_OS}/
)
target_link_libraries(simpletx PUBLIC Config EventManager HAL app_common)
