// SPDX-License-Identifier: ISC
// Copyright (c) 2019, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2024, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include "camera.h"

#include <architecture/utilities/astroConstants.h>
#include <architecture/utilities/eigenSupport.h>
#include <architecture/utilities/linearAlgebra.h>
#include <architecture/utilities/logging.h>

#include <string.h>

void Camera::reset(uint64_t currentSimNanos) {}

/*!
 * Adjusts the HSV values of each pixel.
 * Can be used to shift the hue, saturation, and brightness of an image.
 * @param mSrc source image
 * @param mDst destination of modified image
 * @return void
 */
void Camera::hsvAdjust(cv::Mat const &mSrc, cv::Mat &mDst) {
    cv::Mat localHsv;
    cvtColor(mSrc, localHsv, cv::COLOR_BGR2HSV);

    for (int j = 0; j < mSrc.rows; j++) {
        for (int i = 0; i < mSrc.cols; i++) {
            // Saturation is hsv.at<Vec3b>(j, i)[1] range: [0-255]
            // Value is hsv.at<Vec3b>(j, i)[2] range: [0-255]

            // convert radians to degrees and multiply by 2
            // user assumes range hue range is 0-2pi and not 0-180
            int input_degrees = (int) (this->hsv[0] * R2D);
            int h_360 = (localHsv.at<cv::Vec3b>(j, i)[0] * 2) + input_degrees;
            h_360 = (int) (h_360 - 360 * std::floor(h_360 * (1. / 360.)));
            h_360 = h_360 / 2;
            if (h_360 == 180) { h_360 = 0; }
            localHsv.at<cv::Vec3b>(j, i)[0] = (unsigned char) h_360;

            int values[3];
            for (int k = 1; k < 3; k++) {
                values[k] = (int) (localHsv.at<cv::Vec3b>(j, i)[k] * (this->hsv[k] / 100. + 1.));
                // saturate S and V values to [0,255]
                if (values[k] < 0) { values[k] = 0; }
                if (values[k] > 255) { values[k] = 255; }
                localHsv.at<cv::Vec3b>(j, i)[k] = (unsigned char) values[k];
            }
        }
    }
    cvtColor(localHsv, mDst, cv::COLOR_HSV2BGR);
}

/*!
 * Adjusts the BGR values of each pixel by a percent value.
 * Can be used to simulate a sensor with different sensitivities to B, G, and R.
 * @param mSrc source image
 * @param mDst destination of modified image
 * @return void
 */
void Camera::bgrAdjustPercent(cv::Mat const &mSrc, cv::Mat &mDst) {
    cv::Mat mBGR = cv::Mat(mSrc.size(), mSrc.type());
    mSrc.convertTo(mBGR, mSrc.type());

    // BGR values range [0, 255]
    // if value after adjustment is < 0 take 0
    // if value after is > 255 take 255
    for (int j = 0; j < mSrc.rows; j++) {
        for (int i = 0; i < mSrc.cols; i++) {
            int values[3];
            for (int k = 0; k < 3; k++) {
                values[k] = (int) (mBGR.at<cv::Vec3b>(j, i)[k] * (this->bgrPercent[k] / 100. + 1.));
                // deal with overflow
                if (values[k] < 0) { values[k] = 0; }
                if (values[k] > 255) { values[k] = 255; }
                mBGR.at<cv::Vec3b>(j, i)[k] = (unsigned char) values[k];
            }
        }
    }
    mBGR.convertTo(mDst, mSrc.type());
}

/*!
 * Adds gaussian noise to an image.
 * Can be used to add color noise and dark current.
 * @param mSrc source image
 * @param mDst destination of modified image
 * @param Mean mean pixel value
 * @param StdDev standard deviation of pixel value
 * @return void
 */
void Camera::addGaussianNoise(cv::Mat const &mSrc, cv::Mat &mDst, double Mean, double StdDev) {
    cv::Mat mSrc_16SC;
    // CV_16SC3 means signed 16 bit shorts three channels
    cv::Mat mGaussian_noise = cv::Mat(mSrc.size(), CV_16SC3);
    /*!  Generates random noise in a normal distribution.*/
    randn(mGaussian_noise, cv::Scalar::all(Mean), cv::Scalar::all(StdDev));

    mSrc.convertTo(mSrc_16SC, CV_16SC3);
    /*!  Adds the noise layer to the image layer with a weighted add to prevent overflowing the pixels.*/
    addWeighted(mSrc_16SC, 1.0, mGaussian_noise, 1.0, 0.0, mSrc_16SC);
    mSrc_16SC.convertTo(mDst, mSrc.type());
}

/*!
 * Adds dead and hot pixels to an image.
 * @param mSrc source image
 * @param mDst destination of modified image
 * @param pa probability of dead pixels
 * @param pb probability of hot pixels
 * @return void
 */
void Camera::addSaltPepper(cv::Mat const &mSrc, cv::Mat &mDst, float pa, float pb) {
    /*! These lines will make the hot and dead pixels different every time.*/
    // uint64 initValue = time(0);
    // RNG rng(initValue);

    /*! This line makes the hot and dead pixels the same frame to frame.*/
    cv::RNG rng;

    /*!  Determines the amount of hot/dead pixels based on the input probabilities.*/
    int amount1 = (int) (mSrc.rows * mSrc.cols * pa);
    int amount2 = (int) (mSrc.rows * mSrc.cols * pb);

    cv::Mat mSaltPepper = cv::Mat(mSrc.size(), mSrc.type());
    mSrc.convertTo(mSaltPepper, mSrc.type());

    cv::Vec3b black;
    black.val[0] = 0;
    black.val[1] = 0;
    black.val[2] = 0;

    cv::Vec3b white;
    white.val[0] = 255;
    white.val[1] = 255;
    white.val[2] = 255;

    /*!  Chooses random pixels to be stuck or dead in the amount calculated previously.*/
    for (int counter = 0; counter < amount1; counter++) {
        mSaltPepper.at<cv::Vec3b>(rng.uniform(0, mSaltPepper.rows), rng.uniform(0, mSaltPepper.cols)) = black;
    }

    for (int counter = 0; counter < amount2; counter++) {
        mSaltPepper.at<cv::Vec3b>(rng.uniform(0, mSaltPepper.rows), rng.uniform(0, mSaltPepper.cols)) = white;
    }

    mSaltPepper.convertTo(mDst, mSrc.type());
}

/*!
 * Adds a cosmic ray to an image. The ray is modelled as a single pixel wide white line.
 * @param mSrc source image
 * @param mDst destination of modified image
 * @param probThreshhold probability of getting a ray each frame
 * @param randOffset if adding multiple rays pass in the number of each to guarantee a random ray
 * @param maxSize max length of cosmic ray
 * @return void
 */
void Camera::addCosmicRay(cv::Mat const &mSrc, cv::Mat &mDst, float probThreshhold, double randOffset, int maxSize) {
    /*! Uses the current sim time and the random offset to ensure a different ray every time.*/
    uint64 initValue = this->localcurrentSimNanos;
    cv::RNG rng((uint64) (initValue + time(0) + randOffset));

    float prob = (float) (rng.uniform(0.0, 1.0));
    if (prob > probThreshhold) {
        cv::Mat mCosmic = cv::Mat(mSrc.size(), mSrc.type());
        mSrc.convertTo(mCosmic, mSrc.type());

        /*!  Chooses a random point on the image. Then chooses a second random point within 50 pixels
         * in either direction.*/
        int x = rng.uniform(0, mCosmic.rows);
        int y = rng.uniform(0, mCosmic.cols);
        int deltax = rng.uniform(-maxSize / 2, maxSize / 2);
        int deltay = rng.uniform(-maxSize / 2, maxSize / 2);

        cv::Point p1 = cv::Point(x, y);
        cv::Point p2 = cv::Point(x + deltax, y + deltay);
        line(mCosmic, p1, p2, cv::Scalar(255, 255, 255), 1, cv::LINE_8);

        mCosmic.convertTo(mDst, mSrc.type());
    }
}

/*!
 * Adds a user specified number of cosmic rays to an image. Rays are modelled as a single pixel wide white line.
 * The maximum length is hard-coded as 50 pixels.
 * @param mSrc source image
 * @param mDst destination of modified image
 * @param num number of cosmic rays to be added
 * @return void
 */
void Camera::addCosmicRayBurst(cv::Mat const &mSrc, cv::Mat &mDst, double num) {
    cv::Mat mCosmic = cv::Mat(mSrc.size(), mSrc.type());
    mSrc.convertTo(mCosmic, mSrc.type());
    for (int i = 0; i < std::round(num); i++) {
        /*! Threshold defined such that 1 provides a 1/50 chance of getting a ray, and 10 will get about
         * 5 rays per image. Currently length is limited to 50 pixels*/
        this->addCosmicRay(mCosmic, mCosmic, (float) (1 / (std::pow(num, 2))), i + 1, 50);
    }
    mCosmic.convertTo(mDst, mSrc.type());
}

/*!
 * Applies all of the various perturbations to an image with user specified levels.
 * Each parameter is a double scaling actor. A parameter of 0 will result in the respective perturbation not
 * being applied.
 * @param mSource source image
 * @param mDst destination of modified image
 * @return void
 */
void Camera::applyFilters(cv::Mat &mSource, cv::Mat &mDst) {
    cv::Mat mFilters(mSource.size(), mSource.type());
    mSource.convertTo(mFilters, mSource.type());

    if (this->gaussian > 0) {
        float scale = 2;
        this->addGaussianNoise(mFilters, mFilters, 0, this->gaussian * scale);
        cv::threshold(mFilters, mFilters, this->gaussian * 6, 255, cv::THRESH_TOZERO);
    }
    if (this->blurParam > 0) {
        int blurSize = (int) std::round(this->blurParam);
        if (blurSize % 2 == 0) { blurSize += 1; }
        cv::blur(mFilters, mFilters, cv::Size(blurSize, blurSize), cv::Point(-1, -1));
    }
    if (this->darkCurrentIntensity > 0) {
        float scale = 15;
        this->addGaussianNoise(mFilters, mFilters, this->darkCurrentIntensity * scale, 0.0);
    }
    if (this->hsv.cwiseAbs().sum() > 0.00001) { this->hsvAdjust(mFilters, mFilters); }
    if (this->bgrPercent.cwiseAbs().sum() != 0) { this->bgrAdjustPercent(mFilters, mFilters); }
    if (this->saltPepper > 0) {
        float scale = 0.00002f;
        this->addSaltPepper(mFilters, mFilters, (float) (this->saltPepper * scale), (float) (this->saltPepper * scale));
    }
    if (this->cosmicRays > 0) { this->addCosmicRayBurst(mFilters, mFilters, std::round(this->cosmicRays)); }

    mFilters.convertTo(mDst, mSource.type());
}

/*! Publish the camera model and, if an input image is available, its corrupted copy.
 @param currentSimNanos The clock time at which the function was called (nanoseconds)
 */
void Camera::updateState(uint64_t currentSimNanos) {
    this->localcurrentSimNanos = currentSimNanos;
    this->cameraModelOutMsg.write(this->buildModelPayload(), this->moduleID, currentSimNanos);

    std::string localPath;
    CameraImageMsgPayload imageBuffer = {};
    CameraImageMsgPayload imageOut = {};
    cv::Mat imageCV;
    cv::Mat blurred;
    if (this->saveDir != "") { localPath = this->saveDir + std::to_string(currentSimNanos * 1E-9) + ".png"; }
    /*! - Read in the bitmap*/
    if (this->imageInMsg.isLinked()) { imageBuffer = this->imageInMsg(); }
    /* Added for debugging purposes*/
    if (!this->filename.empty()) {
        imageCV = imread(this->filename, cv::IMREAD_COLOR);
        this->applyFilters(imageCV, blurred);
        if (this->saveImages == 1) {
            if (!cv::imwrite(localPath, blurred)) {
                xmera::logging::get(this->modelTag)->warn("camera: wasn't able to save the camera module image");
            }
        }
    } else if (imageBuffer.valid == 1 && imageBuffer.timeTag >= currentSimNanos) {
        /*! - Recast image pointer to CV type*/
        std::vector<unsigned char> vectorBuffer(
            (char*) imageBuffer.imagePointer,
            (char*) imageBuffer.imagePointer + imageBuffer.imageBufferLength
        );
        imageCV = cv::imdecode(vectorBuffer, cv::IMREAD_COLOR);

        this->applyFilters(imageCV, blurred);
        if (this->saveImages == 1) {
            if (!cv::imwrite(localPath, blurred)) {
                xmera::logging::get(this->modelTag)->warn("camera: wasn't able to save the camera module image");
            }
        }
        /*! If the permanent image buffer is not populated, it will be equal to null*/
        if (this->pointImageOut != nullptr) {
            free(this->pointImageOut);
            this->pointImageOut = nullptr;
        }
        /*! - Encode the cv mat into a png for the future modules to decode it the same way */
        std::vector<unsigned char> buf;
        cv::imencode(".png", blurred, buf);
        /*! - Output the saved image */
        imageOut.valid = 1;
        imageOut.timeTag = imageBuffer.timeTag;
        imageOut.cameraID = imageBuffer.cameraID;
        imageOut.imageType = imageBuffer.imageType;
        imageOut.imageBufferLength = (int32_t) buf.size();
        this->pointImageOut = malloc(imageOut.imageBufferLength * sizeof(char));
        memcpy(this->pointImageOut, &buf[0], imageOut.imageBufferLength * sizeof(char));
        imageOut.imagePointer = this->pointImageOut;

        this->imageOutMsg.write(imageOut, this->moduleID, currentSimNanos);
    } else {
        /*! - If no image is present, write zeros in message */
        this->imageOutMsg.write(imageOut, this->moduleID, currentSimNanos);
    }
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
