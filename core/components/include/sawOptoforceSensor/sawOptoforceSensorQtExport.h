// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2014-2018 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2014-10-07

// check if this module is build as a DLL
#ifdef sawOptoforceSensorQt_EXPORTS
#define CISST_THIS_LIBRARY_AS_DLL
#endif

// include common defines
#include <cisstCommon/cmnExportMacros.h>

// avoid impact on other modules
#undef CISST_THIS_LIBRARY_AS_DLL
