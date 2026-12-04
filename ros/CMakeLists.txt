# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2015-2026 Johns Hopkins University

cmake_minimum_required(VERSION 3.10)
project (optoforce VERSION 1.2.0)

# first test for ROS1
set (ROS1_depends cisst_ros_crtk roscpp roslib)

find_package (catkin QUIET
  COMPONENTS
  ${ROS1_depends})

# ROS 1
if (catkin_FOUND)
  set (ROS_VERSION 1)
  catkin_package (CATKIN_DEPENDS ${ROS1_depends})
  include_directories (${catkin_INCLUDE_DIRS})
else (catkin_FOUND)

  # look for ROS2
  find_package (ament_cmake QUIET)
  if (ament_cmake_FOUND)
    set (ROS_VERSION 2)
    set (ROS2_depends rclcpp
      std_msgs std_srvs
      geometry_msgs sensor_msgs diagnostic_msgs
      tf2_ros tf2_msgs
      cisst_msgs crtk_msgs
      cisst_ros_bridge cisst_ros_crtk
      )
    foreach (_dep ${ROS2_depends})
      find_package (${_dep} REQUIRED)
    endforeach ()

  endif (ament_cmake_FOUND)
endif (catkin_FOUND)

# find cisst and make sure the required libraries have been compiled
set (REQUIRED_CISST_LIBRARIES
  cisstCommon
  cisstCommonQt
  cisstVector
  cisstVectorQt
  cisstOSAbstraction
  cisstMultiTask
  cisstMultiTaskQt
  cisstParameterTypes)

find_package (cisst 1.2.1 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

if (cisst_FOUND)

  # set paths
  cisst_set_output_path ()

  # sawOptoforceSensor has been compiled within cisst, we should find it automatically
  find_package (sawOptoforceSensor 1.2.0)

  if (sawOptoforceSensor_FOUND)

    # sawOptoforceSensor configuration
    include_directories (${CATKIN_DEVEL_PREFIX}/include ${sawOptoforceSensor_INCLUDE_DIR})
    link_directories (${sawOptoforceSensor_LIBRARY_DIR})

    add_executable (optoforce src/optoforce.cpp)
    target_link_libraries (optoforce
      ${sawOptoforceSensor_LIBRARIES}
      ${catkin_LIBRARIES}
      ${cisst_LIBRARIES})

    install (TARGETS optoforce
      LIBRARY DESTINATION lib/${PROJECT_NAME}
      RUNTIME DESTINATION lib/${PROJECT_NAME}
      LIBRARY DESTINATION lib
      INCLUDES DESTINATION include)

    if (ROS_VERSION EQUAL 2)
      ament_target_dependencies (
        optoforce
        ${ROS2_depends}
        )
      ament_package ()
    endif ()

  else (sawOptoforceSensor_FOUND)
    message ("Information: code in ${CMAKE_CURRENT_SOURCE_DIR} will not be compiled, it requires sawOptoforceSensor")
  endif (sawOptoforceSensor_FOUND)

endif (cisst_FOUND)
