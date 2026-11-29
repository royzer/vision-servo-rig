cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(vision_rig)

# Host <-> MCU UART communication
# START
list(APPEND CMAKE_MODULE_PATH ${ZEPHYR_BASE}/modules/nanopb)
include(nanopb)
set(PROTO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../proto)
set(NANOPB_GENERATE_CPP_APPEND_PATH TRUE)
zephyr_nanopb_sources(
    app
    ${PROTO_DIR}/motor_command.proto
)
# END

target_sources(app PRIVATE src/main.c)
target_sources(app PRIVATE src/tmc2209_callbacks.c)
target_sources(app PRIVATE third_party/TMC-API/tmc/ic/TMC2209/TMC2209.c)
target_include_directories(app PRIVATE third_party/TMC-API/tmc/ic/TMC2209)
