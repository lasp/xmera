// SPDX-License-Identifier: ISC
// Copyright (c) 2018, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2024, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#ifndef _CAMERA_H_
#define _CAMERA_H_

#include <architecture/_GeneralModuleFiles/sys_model.h>
#include <architecture/messaging/messaging.h>
#include <architecture/msgPayloadDef/CameraImageMsgPayload.h>
#include <architecture/msgPayloadDef/CameraModelMsgPayload.h>

#include <stdint.h>

#include <Eigen/Core>
#include <opencv2/core/mat.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <string>

/*! @brief visual camera class */
class Camera : public SysModel {
public:
    Camera() = default;
    ~Camera() = default;

    void updateState(uint64_t currentSimNanos) override;
    void reset(uint64_t currentSimNanos) override;
    void hsvAdjust(cv::Mat const &, cv::Mat &mDst);
    void bgrAdjustPercent(cv::Mat const &, cv::Mat &mDst);
    void addGaussianNoise(cv::Mat const &, cv::Mat &mDst, double, double);
    void addSaltPepper(cv::Mat const &, cv::Mat &mDst, float, float);
    void addCosmicRay(cv::Mat const &, cv::Mat &mDst, float, double, int);
    void addCosmicRayBurst(cv::Mat const &, cv::Mat &mDst, double);
    void applyFilters(cv::Mat &mSource, cv::Mat &mDst);

    void setParentName(std::string const &name);

    std::string getParentName() const {
        return this->parentName;
    }

    void setCameraOn() {
        this->cameraOn = true;
    }

    void setCameraOff() {
        this->cameraOn = false;
    }

    bool isCameraOn() const {
        return this->cameraOn;
    }

    void setCameraId(int id) {
        this->cameraId = id;
    }

    int getCameraId() const {
        return this->cameraId;
    }

    void setResolution(Eigen::Vector2i const &value) {
        this->resolution = value;
    }

    Eigen::Vector2i getResolution() const {
        return this->resolution;
    }

    void setImageCadence(uint64_t const &value) {
        this->imageCadence = value;
    }

    uint64_t getImageCadence() const {
        return this->imageCadence;
    }

    void setFieldOfView(Eigen::Vector2d const &value) {
        this->fieldOfView = value;
    }

    Eigen::Vector2d getFieldOfView() const {
        return this->fieldOfView;
    }

    void setCameraBodyFramePosition(Eigen::Vector3d const &value) {
        this->cameraBodyFramePosition = value;
    }

    Eigen::Vector3d getCameraBodyFramePosition() const {
        return this->cameraBodyFramePosition;
    }

    void setBodyToCameraMrp(Eigen::Vector3d const &value) {
        this->bodyToCameraMrp = value;
    }

    Eigen::Vector3d getBodyToCameraMrp() const {
        return this->bodyToCameraMrp;
    }

    void setFocalLength(double value) {
        this->focalLength = value;
    }

    double getFocalLength() const {
        return this->focalLength;
    }

    void setGaussianPointSpreadFunction(int kernelSize);

    int getGaussianPointSpreadFunction() const {
        return this->gaussianPointSpreadFunction;
    }

    void setReadNoise(double value) {
        this->readNoise = value;
    }

    double getReadNoise() const {
        return this->readNoise;
    }

    void setShotNoise(bool value) {
        this->shotNoise = value;
    }

    bool getShotNoise() const {
        return this->shotNoise;
    }

    void setDarkCurrent(double value) {
        this->darkCurrent = value;
    }

    double getDarkCurrent() const {
        return this->darkCurrent;
    }

    void setSystemGain(double value) {
        this->systemGain = value;
    }

    double getSystemGain() const {
        return this->systemGain;
    }

    void setExposureTime(double value) {
        this->exposureTime = value;
    }

    double getExposureTime() const {
        return this->exposureTime;
    }

    void setGammaCorrection(double value) {
        this->gammaCorrection = value;
    }

    double getGammaCorrection() const {
        return this->gammaCorrection;
    }

    void setApertureRadius(double value) {
        this->apertureRadius = value;
    }

    double getApertureRadius() const {
        return this->apertureRadius;
    }

    void setSensorWidth(double value) {
        this->sensorWidth = value;
    }

    double getSensorWidth() const {
        return this->sensorWidth;
    }

    void setSensorHeight(double value) {
        this->sensorHeight = value;
    }

    double getSensorHeight() const {
        return this->sensorHeight;
    }

    void setIntegrationWeightFactor(double value) {
        this->integrationWeightFactor = value;
    }

    double getIntegrationWeightFactor() const {
        return this->integrationWeightFactor;
    }

    void setFullWellCapacity(double value) {
        this->fullWellCapacity = value;
    }

    double getFullWellCapacity() const {
        return this->fullWellCapacity;
    }

    void setRedQuantumEfficiency(Eigen::Vector3d const &value) {
        this->redQuantumEfficiency = value;
    }

    Eigen::Vector3d getRedQuantumEfficiency() const {
        return this->redQuantumEfficiency;
    }

    void setGreenQuantumEfficiency(Eigen::Vector3d const &value) {
        this->greenQuantumEfficiency = value;
    }

    Eigen::Vector3d getGreenQuantumEfficiency() const {
        return this->greenQuantumEfficiency;
    }

    void setBlueQuantumEfficiency(Eigen::Vector3d const &value) {
        this->blueQuantumEfficiency = value;
    }

    Eigen::Vector3d getBlueQuantumEfficiency() const {
        return this->blueQuantumEfficiency;
    }

    void setHorizontalVignetting(Eigen::VectorXd const &coefficients);

    Eigen::VectorXd getHorizontalVignetting() const {
        return this->horizontalVignetting;
    }

    void setVerticalVignetting(Eigen::VectorXd const &coefficients);

    Eigen::VectorXd getVerticalVignetting() const {
        return this->verticalVignetting;
    }

    void setDistortion(Eigen::VectorXd const &coefficients);

    Eigen::VectorXd getDistortion() const {
        return this->distortion;
    }

    void setTransmission(double value) {
        this->transmission = value;
    }

    double getTransmission() const {
        return this->transmission;
    }

    void setImageFormat(std::string const &value);

    std::string getImageFormat() const {
        return this->imageFormat;
    }

    void setBitDepth(int value) {
        this->bitDepth = value;
    }

    int getBitDepth() const {
        return this->bitDepth;
    }

    void setDarkCurrentPattern(uint32_t value) {
        this->darkCurrentPattern = value;
    }

    uint32_t getDarkCurrentPattern() const {
        return this->darkCurrentPattern;
    }

    void setDarkCurrentStdDeviation(double value) {
        this->darkCurrentStdDeviation = value;
    }

    double getDarkCurrentStdDeviation() const {
        return this->darkCurrentStdDeviation;
    }

    void setIsGrayscale(bool value) {
        this->isGrayscale = value;
    }

    bool getIsGrayscale() const {
        return this->isGrayscale;
    }

    void setPixelDefectPattern(uint32_t value) {
        this->pixelDefectPattern = value;
    }

    uint32_t getPixelDefectPattern() const {
        return this->pixelDefectPattern;
    }

    void setStuckPixelRate(double value) {
        this->stuckPixelRate = value;
    }

    double getStuckPixelRate() const {
        return this->stuckPixelRate;
    }

    void setDeadPixelRate(double value) {
        this->deadPixelRate = value;
    }

    double getDeadPixelRate() const {
        return this->deadPixelRate;
    }

    ReadFunctor<CameraImageMsgPayload> imageInMsg;     //!< camera image input message
    Message<CameraImageMsgPayload> imageOutMsg;        //!< camera image output message
    Message<CameraModelMsgPayload> cameraModelOutMsg;  //!< camera model output message

    std::string filename{};  //!< Filename for module to read an image directly
    std::string saveDir{};   //!< The name of the directory to save images
    int32_t saveImages{};    //!< [-] 1 to save images to file for debugging

    double gaussian{};                                    //!< Gaussian noise level
    double darkCurrentIntensity{};                        //!< Dark current intensity
    double saltPepper{};                                  //!< Stuck and Dark pixels probability
    double cosmicRays{};                                  //!< Random cosmic rays (number)
    double blurParam{};                                   //!< Blur over image in pixels
    Eigen::Vector3d hsv{Eigen::Vector3d::Zero()};         //!< HSV color correction, H (-pi/pi) hue shift, S and V are
                                                          //!< percent multipliers
    Eigen::Vector3d bgrPercent{Eigen::Vector3d::Zero()};  //!< BGR color correction values as percent

private:
    CameraModelMsgPayload buildModelPayload() const;

    std::string parentName{};                                          //!< Name of the body the camera is attached to
    bool cameraOn{};                                                   //!< Is the camera currently taking images
    int cameraId{1};                                                   //!< Camera identification
    Eigen::Vector2i resolution{512, 512};                              //!< [pix] width/height
    uint64_t imageCadence{static_cast<uint64_t>(60 * 1E9)};            //!< [ns] Interval between images
    Eigen::Vector2d fieldOfView{0.7, 0.7};                             //!< [rad] Edge-to-edge field of view, x/y
    Eigen::Vector3d cameraBodyFramePosition{Eigen::Vector3d::Zero()};  //!< [m] Camera position in body frame
    Eigen::Vector3d bodyToCameraMrp{Eigen::Vector3d::Zero()};          //!< Orientation of camera frame relative to body
    double focalLength{};                                              //!< [m] Focal length
    int gaussianPointSpreadFunction{};  //!< Size of square Gaussian point spread function kernel, odd
    double readNoise{};                 //!< [e-] Read noise standard deviation
    bool shotNoise{};                   //!< Model shot noise
    double darkCurrent{};               //!< [e-/s] Dark current
    double systemGain{};                //!< Mapping from current to pixel intensity
    double exposureTime{1};             //!< [s] Time with open shutter
    double gammaCorrection{1};          //!< Gamma correction factor
    double apertureRadius{};            //!< [m] Aperture radius of lens
    double sensorWidth{};               //!< [m] Width of sensor
    double sensorHeight{};              //!< [m] Height of sensor
    double fullWellCapacity{};          //!< [e-] Charge a pixel can store
    double integrationWeightFactor{1};  //!< Weight for integration over wavelength to obtain photo-electrons
    Eigen::Vector3d redQuantumEfficiency{Eigen::Vector3d::Zero()};    //!< QE curve samples, red channel
    Eigen::Vector3d greenQuantumEfficiency{Eigen::Vector3d::Zero()};  //!< QE curve samples, green channel
    Eigen::Vector3d blueQuantumEfficiency{Eigen::Vector3d::Zero()};   //!< QE curve samples, blue channel
    Eigen::VectorXd horizontalVignetting{};  //!< Vignetting polynomial vs horizontal distance from center [deg]
    Eigen::VectorXd verticalVignetting{};    //!< Vignetting polynomial vs vertical distance from center [deg]
    Eigen::VectorXd distortion{};            //!< Distortion coefficients (k1, k2, k3, p1, p2)
    double transmission{};                   //!< Lens transmission rate in [0, 1], constant over wavelength
    std::string imageFormat{};               //!< Image format (raw, png, jpeg)
    int bitDepth{};                          //!< Bit depth if raw format is selected
    uint32_t darkCurrentPattern{};           //!< Seed of the dark current noise pattern
    double darkCurrentStdDeviation{};        //!< [e-/s] Dark current rate standard deviation
    bool isGrayscale{};                      //!< Images are grayscale
    uint32_t pixelDefectPattern{};           //!< Seed of the pixel defect pattern
    double stuckPixelRate{};                 //!< Probability of a stuck pixel
    double deadPixelRate{};                  //!< Probability of a dead pixel

    uint64_t localcurrentSimNanos{};
    void* pointImageOut{nullptr};  //!< image memory referenced by imageOutMsg
};

#endif
