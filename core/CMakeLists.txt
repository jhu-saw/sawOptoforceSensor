# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2016-2026 Johns Hopkins University

cmake_minimum_required(VERSION 3.10)
project (sawOptoforceSensorCore VERSION 1.2.0)

find_package (cisst REQUIRED)

cisst_cpack_settings (
  VENDOR "JHU"
  MAINTAINER "anton.deguet@jhu.edu")

add_subdirectory (components)

set (sawOptoforceSensor_DIR "${sawOptoforceSensorCore_BINARY_DIR}/components")
add_subdirectory (examples)
add_subdirectory (applications)

include (CPack)
cpack_add_component (sawOptoforceSensor)
cpack_add_component (sawOptoforceSensor-Examples
                     DEPENDS sawOptoforceSensor)
cpack_add_component (sawOptoforceSensor-Applications
                     DEPENDS sawOptoforceSensor)
