#
# Copyright (c) 2024 Nordic Semiconductor
#
# SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
#

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(channel_sound_ras_initiator)

FILE(GLOB app_sources src/*.c src/*.cpp)
# NORDIC SDK APP START
target_sources(app PRIVATE
  ${app_sources}
  # Position code shared with the rest of the project (portable C++, tested on a PC with
  # ../../trilateration/test_tracker.cpp): Sofia's trilateration, the tracker, the laser height
  ${CMAKE_CURRENT_LIST_DIR}/../../trilateration/trilateration.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../../trilateration/tracker.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../../trilateration/height_fusion.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../../trilateration/imu_nav.cpp
)
target_include_directories(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../trilateration)

if(CONFIG_IL_TOF)
  # Forward obstacle scan (portable C++, tested on a PC: ../../tof/test_tof_scan.cpp) and
  # ST's VL53L7CX ULD driver with our Zephyr platform layer
  set(ULD ${CMAKE_CURRENT_LIST_DIR}/../../lib/vl53l7cx_uld)
  target_sources(app PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/../../tof/tof_scan.cpp
    ${ULD}/vl53l7cx_api.c
    ${ULD}/platform.c
  )
  target_include_directories(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../tof ${ULD})
endif()

if(CONFIG_IL_MAVLINK)
  set(MAVLINK_LIB ${CMAKE_CURRENT_LIST_DIR}/../../lib/mavlink)
  if(NOT EXISTS ${MAVLINK_LIB}/common/mavlink.h)
    message(FATAL_ERROR "lib/mavlink is empty: run 'git submodule update --init lib/mavlink'")
  endif()
  # The team's MAVLink packer, used as is
  target_sources(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../mavlink/mavlink_packer.cpp)
  target_include_directories(app PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/../../mavlink
    ${MAVLINK_LIB}
  )
  # MAVLink headers use packed structs; silence the noisy GCC warning
  target_compile_options(app PRIVATE -Wno-address-of-packed-member)
endif()
# NORDIC SDK APP END
