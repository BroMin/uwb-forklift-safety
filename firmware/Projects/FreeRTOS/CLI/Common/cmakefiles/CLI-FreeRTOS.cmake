# SPDX-FileCopyrightText: Copyright (c) 2025 Qorvo US, Inc.
# SPDX-License-Identifier: LicenseRef-QORVO-2

cmake_minimum_required(VERSION 3.19)

enable_language(C ASM)

set(EXECUTABLE ${PROJECT_NAME}.elf)

message("Target is ${MY_TARGET}")

add_executable(${EXECUTABLE} ${PROJECT_COMMON}/main.c ${PROJECT_COMMON}/hooks.c)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(USE_BOARD_LIB ON)
set(USE_DIAG_PRINTF ON)

set(CMAKE_C_FLAGS
    "-mcpu=cortex-${PROJECT_ARCH}\
        -mfpu=${PROJECT_FPU}\
        -mfloat-abi=${PROJECT_FP}\
        -mthumb\
        -specs=nano.specs\
        -specs=nosys.specs\
        -fdata-sections\
        -ffunction-sections\
        -std=c11\
        -Wall\
        -D${MY_CPU}\
        ${CMAKE_CUSTOM_C_FLAGS}"
)

set(CMAKE_ASM_FLAGS
    "-mcpu=cortex-${PROJECT_ARCH}\
        -mfpu=${PROJECT_FPU}\
        -mfloat-abi=${PROJECT_FP}\
        -mthumb\
        -fdata-sections\
        -ffunction-sections\
        -Wall\
        -D${MY_CPU}\
        -D__STACK_SIZE=2048\
        -D__HEAP_SIZE=0\
        ${CMAKE_CUSTOM_C_FLAGS}"
)

# CMAKE_BUILD_TYPE=Debug then add -g3 debug flags to CMAKE_C_FLAGS and CMAKE_ASM_FLAGS
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -g3")
  set(CMAKE_ASM_FLAGS "${CMAKE_ASM_FLAGS} -g3")
endif()

set(CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS} -u _printf_float -Wl,--gc-sections,-T${CMAKE_SOURCE_DIR}/${MY_LD_FILE},-Map=${PROJECT_NAME}.map -Wl,--print-memory-usage"
)

# Flags for stack
set(CONFIG_QOSAL_IMPL_FREERTOS 1)

add_definitions(-DCLI_BUILD)

# define a CLI build
set(USE_CLI 1)

# Non-FiRa applications
set(USE_LISTENER 1)
set(USE_SIMPLETX 1)

# MAC regions
set(USE_FIRA 1)

set(CONFIG_QM33 1)

# Disable APPROTECT
set(CONFIG_SOC_PROTECT 0)

# Disable RTT logs for performance reasons
set(CONFIG_LOG OFF)

# 0=NONE 1=ERROR 2=WARNING 3=INFO 4=DEBUG
set(CONFIG_QLOG_LEVEL 3)

# Include external libraries
include(${COMMON_PATH}/uwbstack.cmake)
include(${COMMON_PATH}/dwt_uwbdriver.cmake)
# Read the default Ipatov window in one transaction. The driver and the
# platform share the same limit, including a dummy byte and two address bytes.
if(MY_BOARD STREQUAL "DWM3001CDK" AND USE_DRV_DW3000)
  set(dw_source "${UWB_DRIVER_SOURCE_PATH}/dw3000/dw3000_device.c")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${dw_source}")
  file(READ "${dw_source}" dw_text)
  set(cir_chunk 160)
  math(EXPR cir_spi_bytes "6 * ${cir_chunk} + 3")
  string(REPLACE "CHUNK_CIR_NB_SAMP" "${cir_chunk}U" dw_fast "${dw_text}")
  string(FIND "${dw_fast}" "static int ull_readdiagnostics_acc(" diag_start)
  if(diag_start LESS 0 OR dw_text STREQUAL dw_fast)
    message(FATAL_ERROR "Unexpected DW3000 driver. Check CIR and diagnostic registers.")
  endif()
  string(SUBSTRING "${dw_fast}" 0 ${diag_start} prefix)
  string(SUBSTRING "${dw_fast}" ${diag_start} -1 diag)
  # Only the STS paths use the second bank. Preserve full diagnostics for other APIs.
  string(REPLACE "ull_readfromdevice(dw, STS_DIAG_4_ID, 0U, (uint16_t)offset_0xd, &temp[offset_0xd]);"
                 "if (acc_idx != DWT_ACC_IDX_IP_M) { ull_readfromdevice(dw, STS_DIAG_4_ID, 0U, (uint16_t)offset_0xd, &temp[offset_0xd]); }"
                 diag_fast "${diag}")
  if(diag_fast STREQUAL diag)
    message(FATAL_ERROR "Unexpected Ipatov diagnostics layout.")
  endif()
  # Replace only the full 48-bit CIR copy. Leave compressed modes unchanged.
  configure_file("${CMAKE_CURRENT_LIST_DIR}/cir_memory.h" cir_memory.h COPYONLY)
  string(REPLACE [=[for(uint16_t i = 0U; i < (6U * samp_to_read); i++) {
                *p_wr++ = *p_rd++;
            }]=] [=[cir_copy(p_wr, p_rd, 6U * samp_to_read);
            p_wr += 6U * samp_to_read;]=] cir_fast "${prefix}")
  if(cir_fast STREQUAL prefix)
    message(FATAL_ERROR "Unexpected DW3000 full CIR copy.")
  endif()
  # Preserve SDK addressing, clocks and chunking. Only the listener opts
  # into a destination with space before the IQ data for the dummy byte.
  string(REPLACE "ull_readfromdevice(dw, INDIRECT_POINTER_A_ID, 0U, 1U + (6U * samp_to_read), buf_read);"
    [=[if (mode == DWT_CIR_READ_FULL && p_wr == cir_dma_next)
        {
            ull_readfromdevice(dw, INDIRECT_POINTER_A_ID, 0U, 1U + (6U * samp_to_read), p_wr - 1);
            p_wr += 6U * samp_to_read;
            cir_dma_next = p_wr;
            nb_samp_out += samp_to_read;
            continue;
        }
        ull_readfromdevice(dw, INDIRECT_POINTER_A_ID, 0U, 1U + (6U * samp_to_read), buf_read);]=]
    cir_direct "${cir_fast}")
  if(cir_direct STREQUAL cir_fast)
    message(FATAL_ERROR "Unexpected DW3000 CIR read.")
  endif()
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/dw3000_fast.c" "#include \"cir_memory.h\"\n${cir_direct}${diag_fast}")
  set_source_files_properties("${dw_source}" PROPERTIES HEADER_FILE_ONLY TRUE)
  target_sources(uwbdriver PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/dw3000_fast.c")
endif()

# Include internal libraries
add_subdirectory(ProjectDefinition)
add_subdirectory(${PROJECT_BASE}/SDK_BSP/${MY_BSP} ${MY_BSP})
add_subdirectory(${PROJECT_BASE}/Src/OS/${MY_OS} ${MY_OS})
add_subdirectory(${PROJECT_BASE}/Src/EventManager EventManager)

add_subdirectory(${PROJECT_BASE}/Src/OSAL/Src/${MY_OS} OSAL)
list(APPEND LINK_LIB_LIST "OSAL")

add_subdirectory(${PROJECT_BASE}/Src/Boards/Src/${MY_BOARD} ${MY_BOARD})
list(APPEND LINK_LIB_LIST "Board")

add_subdirectory(${PROJECT_BASE}/Src/HAL/Src/${MY_HAL} HAL)
list(APPEND LINK_LIB_LIST "HAL")

# set l1 config needs (used on Src/UWB/CMakelists.txt)
set(CONFIG_L1_CONFIG_CUSTOM_DEFAULT_USE_DEDICATED_SECTION ON)
set(CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SHA256_SIZE 32)
set(CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SIZE 4096)
# Linker calib flags
set(CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS} \
-Wl,--defsym=CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SHA256_SIZE=${CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SHA256_SIZE}"
)

set(CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS} \
-Wl,--defsym=CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SIZE=${CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SIZE}"
)

# Set qhal needs
set(CONFIG_QHAL_IMPL_NRFX ON)
set(CONFIG_QPLATFORM_IMPL_QM33_QHAL_NON_ZEPHYR ON)
set(CONFIG_QHAL_MAX_GPIO_CALLBACKS 6)

list(APPEND LINK_LIB_LIST "qhal")
add_subdirectory(${PROJECT_BASE}/${LIBS_PATH}/uwb-stack/libs/qhal qhal)

list(APPEND LINK_LIB_LIST "qplatform")
add_subdirectory(${PROJECT_BASE}/${LIBS_PATH}/uwb-stack/libs/qplatform qplatform)

target_compile_definitions(
  qhal PRIVATE CONFIG_QHAL_MAX_GPIO_CALLBACKS=${CONFIG_QHAL_MAX_GPIO_CALLBACKS}
)

target_compile_definitions(qplatform PRIVATE CONFIG_QPLATFORM_IMPL_NRF)

# Keep the SDK intact. The stock 200-byte staging buffers reject longer reads.
if(MY_BOARD STREQUAL "DWM3001CDK" AND USE_DRV_DW3000)
  set(spi_source "${PROJECT_BASE}/${LIBS_PATH}/uwb-stack/libs/qplatform/qm33_qhal_common/src/qplatform.c")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${spi_source}")
  file(READ "${spi_source}" spi_text)
  string(REPLACE "#define DATA_BUFFER_SIZE 200" "#define DATA_BUFFER_SIZE ${cir_spi_bytes}"
                 spi_fast "${spi_text}")
  if(spi_fast STREQUAL spi_text)
    message(FATAL_ERROR "Unexpected QPlatform SPI buffer size. Check DW3000 CIR transfers.")
  endif()
  string(REPLACE "memset(temp_buf, 0x00, read_length);" "cir_clear(temp_buf, read_length);"
                 spi_clear "${spi_fast}")
  string(REPLACE "memcpy(read_buffer, temp_buf, read_length);" "cir_copy(read_buffer, temp_buf, read_length);"
                 spi_copy "${spi_clear}")
  if(spi_clear STREQUAL spi_fast OR spi_copy STREQUAL spi_clear)
    message(FATAL_ERROR "Unexpected QPlatform SPI read.")
  endif()
  string(REPLACE "cir_clear(temp_buf, read_length);"
    [=[cir_clear(temp_buf, read_length);
    if (cir_dma_next && read_buffer == cir_dma_next - 1 && header_length <= 2)
    {
        /* Later chunks temporarily overlap the previous IQ tail. */
        uint8_t saved[3];
        uint8_t *dst = read_buffer - header_length;
        memcpy(saved, dst, header_length + 1U);
        r = qplatform_uwb_spi_transfer(rxtx_size, temp_tx_buf, rxtx_size, dst);
        memcpy(dst, saved, header_length + 1U);
        if (r)
            cir_dma_failed = true;
        return r;
    }]=]
    spi_direct "${spi_copy}")
  if(spi_direct STREQUAL spi_copy)
    message(FATAL_ERROR "Unexpected QPlatform SPI transfer.")
  endif()
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/qplatform_fast.c" "#include \"cir_memory.h\"\n${spi_direct}")
  set_source_files_properties("${spi_source}" TARGET_DIRECTORY qplatform PROPERTIES HEADER_FILE_ONLY TRUE)
  target_sources(qplatform PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/qplatform_fast.c")
endif()

target_link_libraries(qhal PUBLIC HAL)

if(CONFIG_LOG)
  add_subdirectory(${PROJECT_BASE}/Src/Logger logger)
  list(APPEND LINK_LIB_LIST "logger")
endif()

list(APPEND LINK_LIB_LIST "qosal")

add_subdirectory(${PROJECT_BASE}/Src/AppConfig AppConfig)

add_subdirectory(${PROJECT_BASE}/Src/Apps/Src/common AppCommon)
list(APPEND LINK_LIB_LIST "app_common")

add_subdirectory(${PROJECT_BASE}/Src/UWB UWB)
list(APPEND LINK_LIB_LIST "UWB")

add_subdirectory(${PROJECT_BASE}/Src/Apps/Src/reporter reporter)
list(APPEND LINK_LIB_LIST "reporter")

add_subdirectory(${PROJECT_BASE}/Src/Helpers Helpers)
list(APPEND LINK_LIB_LIST "Helpers")

add_subdirectory(${PROJECT_BASE}/Src/Comm Comm)
list(APPEND LINK_LIB_LIST "Interface")

if(USE_LISTENER EQUAL 1)
  add_subdirectory(${PROJECT_BASE}/Src/Apps/Src/listener AppListener)
  list(APPEND LINK_LIB_LIST "listener")
endif()

if(USE_SIMPLETX EQUAL 1)
  add_subdirectory(${PROJECT_BASE}/Src/Apps/Src/simpletx AppSimpleTX)
  list(APPEND LINK_LIB_LIST "simpletx")
endif()

if(USE_FIRA EQUAL 1)
  add_subdirectory(${PROJECT_BASE}/Src/Apps/Src/fira AppFira)
  list(APPEND LINK_LIB_LIST "fira")
endif()

# List all libraries
list(APPEND STATIC_LINK_LIB_LIST "uwbstack_core")

foreach(lib ${LINK_LIB_LIST})
  target_link_libraries(${EXECUTABLE} ${lib})
endforeach(lib in)

foreach(lib ${STATIC_LINK_LIB_LIST})
  target_link_libraries(${EXECUTABLE} ${lib})
endforeach(lib in)

target_link_libraries(${EXECUTABLE} -Wl,--no-whole-archive c m nosys)

add_custom_command(
  TARGET ${PROJECT_NAME}.elf
  POST_BUILD
  # copy target image to other formats
  COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.hex
  COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.bin
)
