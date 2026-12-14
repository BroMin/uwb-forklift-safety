add_library(simpletx STATIC simpletx.c task_simpletx.c)
target_include_directories(
  simpletx PRIVATE ${PROJECT_BASE}/Src/UWB ./ ../../Inc ../common ${MY_OS}/
)
target_link_libraries(simpletx PUBLIC Config EventManager HAL app_common)
