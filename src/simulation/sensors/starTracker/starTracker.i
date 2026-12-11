// SPDX-License-Identifier: ISC
// Copyright (c) 2016, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2025, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

%module starTracker
%{
   #include "starTracker.h"
%}

%include <architecture/_GeneralModuleFiles/swig_conly_data.i>

%include <std_string.i>
%include <architecture/_GeneralModuleFiles/swig_eigen.i>
%include <stdint.i>
%include <architecture/_GeneralModuleFiles/sys_model.i>

%include <attribute.i>
%attribute(StarTracker, Eigen::Matrix3d, dcm_CB, getDcmCB, setDcmCB)
%attribute(StarTracker, Eigen::Matrix3d, PMatrix, getPMatrix, setPMatrix)
%attribute(StarTracker, Eigen::Vector3d, walkBounds, getWalkBounds, setWalkBounds)

%include "starTracker.h"

%include <architecture/msgPayloadDef/SCStatesMsgPayload.h>

%include <architecture/msgPayloadDef/STSensorMsgPayload.h>
