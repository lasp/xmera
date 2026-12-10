// SPDX-License-Identifier: ISC
// Copyright (c) 2026, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#ifndef IMAGE_GENERATOR_H
#define IMAGE_GENERATOR_H

#include <architecture/msgPayloadDef/CameraModelMsgPayload.h>
#include <architecture/msgPayloadDef/ImageDiagnosticsPayload.h>

#include <cstdint>
#include <Eigen/Core>
#include <optional>
#include <vector>

/*! @brief An image produced by an image generator for one camera at one time step */
struct RenderedImage {
    std::vector<uint8_t> buffer{};                        //!< Encoded image bytes
    int8_t imageType{};                                   //!< Number of channels in each pixel
    std::optional<Eigen::Vector2d> centerOfBrightness{};  //!< [pix] True center of brightness, if the generator has it
    ImageDiagnosticsPayload diagnostics{};                //!< Diagnostics computed by the generator
};

/*! @brief Renders images for a Camera. A camera owns at most one generator and drives it every time step. */
class ImageGenerator {
public:
    virtual ~ImageGenerator() = default;

    /*! Prepare the generator for a new simulation run.
     @param currentSimNanos [ns] current simulation time
     */
    virtual void reset(uint64_t currentSimNanos) = 0;

    /*! Bring the generator up to date with the camera and its scene.
     @param camera current camera model
     @param currentSimNanos [ns] current simulation time
     @param imageDue true if the camera calls requestImage in this time step
     */
    virtual void update(CameraModelMsgPayload const &camera, uint64_t currentSimNanos, bool imageDue) = 0;

    /*! Render the camera view at the current time.
     @param camera current camera model
     @param currentSimNanos [ns] current simulation time
     @return the image, or nothing if the generator cannot produce one
     */
    virtual std::optional<RenderedImage>
    requestImage(CameraModelMsgPayload const &camera, uint64_t currentSimNanos) = 0;
};

#endif
