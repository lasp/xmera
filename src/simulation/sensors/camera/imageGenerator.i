// SPDX-License-Identifier: ISC
// Copyright (c) 2026, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

%module(package="xmera.simulation") imageGenerator
%{
   #include <simulation/sensors/camera/imageGenerator.h>
   #include <memory>
%}

%include <std_shared_ptr.i>
%shared_ptr(ImageGenerator)

// Python only passes generators to Camera; the rendering calls stay in C++.
%ignore RenderedImage;
%ignore ImageGenerator::reset;
%ignore ImageGenerator::update;
%ignore ImageGenerator::requestImage;

%include <simulation/sensors/camera/imageGenerator.h>
