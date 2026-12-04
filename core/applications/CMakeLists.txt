# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2016-2026 Johns Hopkins University

# List cisst libraries needed
set (REQUIRED_CISST_LIBRARIES cisstCommon
                              cisstVector
                              cisstNumerical
                              cisstOSAbstraction
                              cisstMultiTask
                              cisstParameterTypes)

# find cisst and make sure the required libraries have been compiled
find_package (cisst COMPONENTS ${REQUIRED_CISST_LIBRARIES})

if (cisst_FOUND)

  if (CISST_HAS_CISSTNETLIB)
    find_package (sawOptoforceSensor REQUIRED)
    include_directories (${sawOptoforceSensor_INCLUDE_DIR})
    link_directories (${sawOptoforceSensor_LIBRARY_DIR})

    add_executable (OptoforceCalib calibration.cpp)

    # link with sawOptoforceSensor library
    target_link_libraries (OptoforceCalib ${sawOptoforceSensor_LIBRARIES} ${cisst_LIBRARIES})

    install (TARGETS OptoforceCalib COMPONENT sawOptoforceSensor-Applications
             RUNTIME DESTINATION bin
             LIBRARY DESTINATION lib
             ARCHIVE DESTINATION lib)
  else ()
    message (STATUS "Information: OptoforceCalib will not be compiled, it requires CISST_HAS_CISSTNETLIB")
  endif ()

else (cisst_FOUND)
  message ("Information: OptoforceCalib will not be compiled, it requires ${REQUIRED_CISST_LIBRARIES}")
endif (cisst_FOUND)
