add_library(simpletx STATIC simpletx.c task_simpletx.c)
set(TAG_MAC "2" CACHE STRING "Default decimal tag address")
if(NOT TAG_MAC MATCHES "^[1-9][0-9]*$" OR TAG_MAC LESS 2 OR TAG_MAC GREATER 65534)
  message(FATAL_ERROR "TAG_MAC must be 2..65534")
endif()
target_compile_definitions(simpletx PRIVATE TAG_MAC=${TAG_MAC})
target_include_directories(
  simpletx PRIVATE ${PROJECT_BASE}/Src/UWB ./ ../../Inc ../common ${MY_OS}/
)
target_link_libraries(simpletx PUBLIC Config EventManager HAL app_common)
