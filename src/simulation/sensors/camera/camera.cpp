// SPDX-License-Identifier: ISC
// Copyright (c) 2019, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2024, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include "camera.h"

#include <architecture/utilities/eigenSupport.h>
#include <architecture/utilities/logging.h>

#include <string.h>

void Camera::reset(uint64_t currentSimNanos) {}

void Camera::updateState(uint64_t currentSimNanos) {
    this->cameraModelOutMsg.write(this->buildModelPayload(), this->moduleID, currentSimNanos);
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
