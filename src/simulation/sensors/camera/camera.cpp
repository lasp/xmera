// SPDX-License-Identifier: ISC
// Copyright (c) 2019, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2024, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include "camera.h"

#include <architecture/utilities/eigenSupport.h>
#include <architecture/utilities/logging.h>

#include <string.h>

#include <filesystem>
#include <fstream>

void Camera::reset(uint64_t currentSimNanos) {
    if (this->imageGenerator) { this->imageGenerator->reset(currentSimNanos); }
}

/*! Publish the camera model and, when an image is due, the image from the image generator.
 @param currentSimNanos [ns] current simulation time
 */
void Camera::updateState(uint64_t currentSimNanos) {
    CameraModelMsgPayload const model = this->buildModelPayload();
    this->cameraModelOutMsg.write(model, this->moduleID, currentSimNanos);

    if (!this->imageGenerator) { return; }
    bool const imageDue = this->cameraOn && this->imageCadence > 0 && currentSimNanos % this->imageCadence == 0;
    this->imageGenerator->update(model, currentSimNanos, imageDue);
    if (!imageDue) { return; }
    if (auto image = this->imageGenerator->requestImage(model, currentSimNanos)) {
        this->writeImage(std::move(*image), currentSimNanos);
    }
}

void Camera::writeImage(RenderedImage &&image, uint64_t currentSimNanos) {
    this->imageBuffer = std::move(image.buffer);

    CameraImageMsgPayload imagePayload = {};
    imagePayload.timeTag = currentSimNanos;
    imagePayload.valid = this->imageBuffer.empty() ? 0 : 1;
    imagePayload.cameraID = this->cameraId;
    imagePayload.imagePointer = this->imageBuffer.data();
    imagePayload.imageBufferLength = static_cast<int32_t>(this->imageBuffer.size());
    imagePayload.imageType = image.imageType;
    this->imageOutMsg.write(imagePayload, this->moduleID, currentSimNanos);

    OpNavCOBMsgPayload centerOfBrightnessPayload = {};
    centerOfBrightnessPayload.timeTag = currentSimNanos;
    centerOfBrightnessPayload.cameraID = this->cameraId;
    if (image.centerOfBrightness) {
        centerOfBrightnessPayload.valid = true;
        eigenVectorToCArray(*image.centerOfBrightness, centerOfBrightnessPayload.centerOfBrightness);
    }
    this->centerOfBrightnessOutMsg.write(centerOfBrightnessPayload, this->moduleID, currentSimNanos);

    this->imageDiagnosticsOutMsg.write(image.diagnostics, this->moduleID, currentSimNanos);

    if (!this->imageSaveDirectory.empty() && !this->imageBuffer.empty()) { this->saveImage(currentSimNanos); }
}

/*! Write the current image bytes to <imageSaveDirectory>/<time in seconds>.<png|raw>.
 @param currentSimNanos [ns] current simulation time
 */
void Camera::saveImage(uint64_t currentSimNanos) const {
    std::string const extension = this->imageFormat == "RAW" ? ".raw" : ".png";
    std::filesystem::path const path =
        std::filesystem::path(this->imageSaveDirectory) / (std::to_string(currentSimNanos * 1E-9) + extension);
    std::ofstream file(path, std::ios::binary);
    file.write(reinterpret_cast<char const*>(this->imageBuffer.data()), this->imageBuffer.size());
    if (!file) { xmera::logging::get(this->modelTag)->warn("Unable to save the camera image to {}", path.string()); }
}

void Camera::setImageSaveDirectory(std::string const &directory) {
    this->imageSaveDirectory = directory;
}

std::string Camera::getImageSaveDirectory() const {
    return this->imageSaveDirectory;
}

void Camera::setImageGenerator(std::shared_ptr<ImageGenerator> generator) {
    this->imageGenerator = std::move(generator);
}

std::shared_ptr<ImageGenerator> Camera::getImageGenerator() const {
    return this->imageGenerator;
}

CameraModelMsgPayload Camera::buildModelPayload() const {
    CameraModelMsgPayload payload = {};
    payload.cameraId = this->cameraId;
    strcpy(payload.parentName, this->parentName.c_str());
    payload.resolution[0] = this->resolution[0];
    payload.resolution[1] = this->resolution[1];
    payload.renderRate = this->imageCadence;
    payload.fieldOfView[0] = this->fieldOfView[0];
    payload.fieldOfView[1] = this->fieldOfView[1];
    payload.isOn = this->cameraOn;
    eigenVectorToCArray(this->cameraBodyFramePosition, payload.cameraBodyFramePosition);
    eigenVectorToCArray(this->bodyToCameraMrp, payload.bodyToCameraMrp);
    payload.focalLength = this->focalLength;
    payload.gaussianPointSpreadFunction = this->gaussianPointSpreadFunction;
    payload.readNoise = this->readNoise;
    payload.shotNoise = this->shotNoise;
    payload.darkCurrent = this->darkCurrent;
    payload.systemGain = this->systemGain;
    payload.exposureTime = this->exposureTime;
    payload.gammaCorrection = this->gammaCorrection;
    payload.apertureRadius = this->apertureRadius;
    payload.sensorWidth = this->sensorWidth;
    payload.sensorHeight = this->sensorHeight;
    payload.fullWellCapacity = this->fullWellCapacity;
    payload.integrationWeightFactor = this->integrationWeightFactor;
    eigenVectorToCArray(this->redQuantumEfficiency, payload.redQuantumEfficiency);
    eigenVectorToCArray(this->greenQuantumEfficiency, payload.greenQuantumEfficiency);
    eigenVectorToCArray(this->blueQuantumEfficiency, payload.blueQuantumEfficiency);
    eigenMatrixXToCArray(this->horizontalVignetting, payload.horizontalVignetting);
    eigenMatrixXToCArray(this->verticalVignetting, payload.verticalVignetting);
    eigenMatrixXToCArray(this->distortion, payload.distortion);
    payload.transmission = this->transmission;
    strcpy(payload.imageFormat, this->imageFormat.c_str());
    payload.bitDepth = this->bitDepth;
    payload.darkCurrentPattern = this->darkCurrentPattern;
    payload.darkCurrentStdDeviation = this->darkCurrentStdDeviation;
    payload.isGrayscale = this->isGrayscale;
    payload.pixelDefectPattern = this->pixelDefectPattern;
    payload.stuckPixelRate = this->stuckPixelRate;
    payload.deadPixelRate = this->deadPixelRate;
    return payload;
}

void Camera::setGaussianPointSpreadFunction(int kernelSize) {
    if (kernelSize % 2 == 1) {
        this->gaussianPointSpreadFunction = kernelSize;
    } else {
        xmera::logging::get(this->modelTag)->error("Gaussian point spread function size must be odd.");
    }
}

void Camera::setHorizontalVignetting(Eigen::VectorXd const &coefficients) {
    if (coefficients.size() <= MAX_POLY_COEFF) {
        this->horizontalVignetting = coefficients;
    } else {
        xmera::logging::get(this->modelTag)
            ->error("Horizontal vignetting must have at most {} coefficients.", MAX_POLY_COEFF);
    }
}

void Camera::setVerticalVignetting(Eigen::VectorXd const &coefficients) {
    if (coefficients.size() <= MAX_POLY_COEFF) {
        this->verticalVignetting = coefficients;
    } else {
        xmera::logging::get(this->modelTag)
            ->error("Vertical vignetting must have at most {} coefficients.", MAX_POLY_COEFF);
    }
}

void Camera::setDistortion(Eigen::VectorXd const &coefficients) {
    if (coefficients.size() <= MAX_POLY_COEFF) {
        this->distortion = coefficients;
    } else {
        xmera::logging::get(this->modelTag)->error("Distortion must have at most {} coefficients.", MAX_POLY_COEFF);
    }
}

void Camera::setImageFormat(std::string const &format) {
    if (format.size() < MAX_FORMAT_LENGTH) {
        this->imageFormat = format;
    } else {
        xmera::logging::get(this->modelTag)
            ->error("Image format must be shorter than {} characters.", MAX_FORMAT_LENGTH);
    }
}

void Camera::setParentName(std::string const &name) {
    if (name.size() < MAX_STRING_LENGTH) {
        this->parentName = name;
    } else {
        xmera::logging::get(this->modelTag)
            ->error("Parent name must be shorter than {} characters.", MAX_STRING_LENGTH);
    }
}
