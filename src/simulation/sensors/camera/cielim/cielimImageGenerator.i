// SPDX-License-Identifier: ISC
// Copyright (c) 2023, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

%module cielimImageGenerator
%{
    #include "cielimImageGenerator.h"
%}

%include <std_string.i>
%include <architecture/_GeneralModuleFiles/swig_conly_data.i>
%include <architecture/_GeneralModuleFiles/swig_eigen.i>
%include <std_vector.i>

%import <simulation/sensors/camera/imageGenerator.i>
%include <std_shared_ptr.i>
%shared_ptr(CielimImageGenerator)

%include "cielimImageGenerator.h"
%template(SpiceBodyVector) std::vector<SpiceBody>;

%include <architecture/msgPayloadDef/SCStatesMsgPayload.h>
%include <architecture/msgPayloadDef/ImageDiagnosticsPayload.h>
%include <architecture/msgPayloadDef/SpicePlanetStateMsgPayload.h>
%include <architecture/msgPayloadDef/EpochMsgPayload.h>
%include <architecture/msgPayloadDef/CelestialBodyParametersMsgPayload.h>
%include <architecture/msgPayloadDef/CameraRenderingMsgPayload.h>
