// SPDX-License-Identifier: ISC
// Copyright (c) 2023, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2023, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include "cielimImageGenerator.h"

#include <google/protobuf/util/delimited_message_util.h>

#include <cassert>
#include <filesystem>

namespace {
    constexpr uint64_t neverWritten = UINT64_MAX;

    /*! Copy a linked message into its payload and flag it fresh if it was written since the last read. */
    template<typename T>
    void readMessage(ReadFunctor<T> &message, MessageStatus &status, T &payload) {
        if (!message.isLinked()) { return; }
        payload = message();
        if (message.isWritten() && message.timeWritten() != status.lastTimeTag) {
            status.lastTimeTag = message.timeWritten();
            status.dataFresh = true;
        }
    }

    // Cielim reports pixel coordinates from the pixel corner; the simulation uses the pixel center.
    Eigen::Vector2d const pixelCenterOffset{0.5, 0.5};
}  // namespace

/*! Connect to Cielim if needed, reset message freshness, and open the save file.
 @param currentSimNanos [ns] current simulation time
 */
void CielimImageGenerator::reset(uint64_t currentSimNanos) {
    if (this->opNavMode != ClosedLoopMode::OPEN_LOOP || this->liveStream) {
        if (!this->connector.isConnected()) { this->connector.connect(); }
    }

    for (MessageStatus* status :
         {&this->spacecraftMessageStatus,
          &this->epochMessageStatus,
          &this->cameraRenderingMessageStatus,
          &this->imageDiagnosticsMessageStatus}) {
        *status = MessageStatus{};
    }
    std::size_t const bodyCount = this->celestialBodiesList.size();
    this->celestialParametersMessageStatus.assign(bodyCount, MessageStatus{});
    // Bodies are sent on the first frame even when their state message is not linked.
    this->spiceBodyMessageStatus.assign(bodyCount, MessageStatus{neverWritten, true});

    this->frameNumber = -1;
    this->sceneSent = false;

    if (this->saveFile) {
        std::string temporaryFilename = this->protoFilename;
        for (int i = 1; i < 1'000; ++i) {
            if (!std::filesystem::exists(temporaryFilename)) {
                this->protoFilename = temporaryFilename;
                break;
            }
            temporaryFilename = this->protoFilename + "_" + std::to_string(i);
        }
        this->outputStream = std::ofstream(this->protoFilename, std::ios_base::app | std::ios_base::binary);
    }
}

void CielimImageGenerator::readMessages() {
    readMessage(this->spacecraftInMsg, this->spacecraftMessageStatus, this->spacecraftPayload);
    readMessage(this->epochInMsg, this->epochMessageStatus, this->epochPayload);
    readMessage(this->cameraRenderingInMsg, this->cameraRenderingMessageStatus, this->cameraRenderingPayload);
    readMessage(this->imageDiagnosticsInMsg, this->imageDiagnosticsMessageStatus, this->imageDiagnosticsPayload);
    for (std::size_t i = 0; i < this->celestialBodiesList.size(); ++i) {
        SpiceBody &body = this->celestialBodiesList[i];
        readMessage(body.spiceStateMessage, this->spiceBodyMessageStatus[i], body.spiceStatePayload);
        readMessage(
            body.celestialParametersMessage,
            this->celestialParametersMessageStatus[i],
            body.celestialParametersPayload
        );
    }
}

/*! Send the scene and camera to Cielim and save them to file.
 @param camera current camera model
 @param currentSimNanos [ns] current simulation time
 @param imageDue true if the camera requests an image in this time step
 */
void CielimImageGenerator::update(CameraModelMsgPayload const &camera, uint64_t currentSimNanos, bool imageDue) {
    this->frameNumber += 1;
    this->readMessages();
    this->sceneSent = false;
    if (currentSimNanos == 0) { return; }

    auto message = cielimMessage::CielimMessage();

    auto* time = new cielimMessage::TimeStamp();
    time->set_framenumber(this->frameNumber);
    time->set_simtimeelapsed(static_cast<double>(currentSimNanos));
    message.set_allocated_currenttime(time);

    if (this->epochMessageStatus.dataFresh) {
        auto* epoch = new cielimMessage::EpochDateTime();
        epoch->set_year(this->epochPayload.year);
        epoch->set_month(this->epochPayload.month);
        epoch->set_day(this->epochPayload.day);
        epoch->set_hours(this->epochPayload.hours);
        epoch->set_minutes(this->epochPayload.minutes);
        epoch->set_seconds(this->epochPayload.seconds);
        message.set_allocated_epoch(epoch);
        this->epochMessageStatus.dataFresh = false;
    }

    this->addCelestialBodies(message);

    if (this->spacecraftInMsg.isLinked() && this->spacecraftMessageStatus.dataFresh) {
        auto* spacecraft = new cielimMessage::Spacecraft();
        spacecraft->set_spacecraftname("cielim_sat");
        for (int i = 0; i < 3; i++) {
            spacecraft->add_position(this->spacecraftPayload.r_BN_N[i]);
            spacecraft->add_velocity(this->spacecraftPayload.v_BN_N[i]);
            spacecraft->add_attitude(this->spacecraftPayload.sigma_BN[i]);
        }
        message.set_allocated_spacecraft(spacecraft);
    }

    this->addCamera(message, camera);
    this->addRendering(message);

    // ALL_FRAMES keeps Cielim in lock-step at every time step, so the run can be watched.
    // REQUESTED_FRAMES only steps Cielim when an image is due, which is faster but cannot be watched.
    if (this->opNavMode == ClosedLoopMode::ALL_FRAMES
        || (this->opNavMode == ClosedLoopMode::REQUESTED_FRAMES && imageDue) || this->liveStream) {
        this->connector.send(message);
        this->sceneSent = true;
    }

    if (this->saveFile) { google::protobuf::util::SerializeDelimitedToOstream(message, &this->outputStream); }
}

/*! Request the camera image of the scene sent in this time step.
 @param camera current camera model
 @param currentSimNanos [ns] current simulation time
 @return the image, or nothing in open loop or if no scene was sent
 */
std::optional<RenderedImage>
CielimImageGenerator::requestImage(CameraModelMsgPayload const &camera, uint64_t currentSimNanos) {
    if (!this->sceneSent) { return std::nullopt; }

    std::optional<RenderedImage> image;
    if (this->opNavMode != ClosedLoopMode::OPEN_LOOP) {
        ImageData imageData = this->connector.requestImage(camera.cameraId);
        image.emplace();
        image->buffer = std::move(imageData.imageBuffer);
        image->imageType = 3;

        ImageDiagnosticsPayload &diagnostics = image->diagnostics;
        diagnostics.threshold = this->imageDiagnosticsPayload.threshold;
        for (int i = 0; i < 2; ++i) {
            diagnostics.areaOfInterestCenter[i] = this->imageDiagnosticsPayload.areaOfInterestCenter[i];
            diagnostics.areaOfInterestWidthHeight[i] = this->imageDiagnosticsPayload.areaOfInterestWidthHeight[i];
        }
        if (imageData.centerOfBrightness) {
            image->centerOfBrightness = *imageData.centerOfBrightness + pixelCenterOffset;
            diagnostics.centerOfBrightness[0] = (*image->centerOfBrightness)[0];
            diagnostics.centerOfBrightness[1] = (*image->centerOfBrightness)[1];
        }
        if (imageData.brightPixels) { diagnostics.totalBrightPixels = *imageData.brightPixels; }
        if (imageData.coverage) { diagnostics.coverage = *imageData.coverage; }
    }
    this->connector.ping();
    return image;
}

void CielimImageGenerator::addCelestialBodies(cielimMessage::CielimMessage &message) {
    for (std::size_t k = 0; k < this->spiceBodyMessageStatus.size(); ++k) {
        if (!this->spiceBodyMessageStatus[k].dataFresh) { continue; }
        SpiceBody const &body = this->celestialBodiesList.at(k);
        cielimMessage::CelestialBody* celestialBody = message.add_celestialbodies();
        celestialBody->set_bodyname(body.name);
        for (int i = 0; i < 3; i++) {
            celestialBody->add_position(body.spiceStatePayload.PositionVector[i]);
            celestialBody->add_velocity(body.spiceStatePayload.VelocityVector[i]);
            for (int j = 0; j < 3; j++) { celestialBody->add_attitude(body.spiceStatePayload.J20002Pfix[i][j]); }
        }
        celestialBody->set_centralbody(body.isCentralBody);

        if (!body.celestialParametersMessage.isLinked() || !this->celestialParametersMessageStatus[k].dataFresh) {
            continue;
        }
        CelestialBodyParametersMsgPayload const &parameters = body.celestialParametersPayload;
        auto* perlinNoise = new cielimMessage::PerlinNoise();
        perlinNoise->set_octavecount(parameters.perlinNoiseOctaveCount);
        perlinNoise->set_baseamplitude(parameters.perlinNoiseBaseAmplitude);
        perlinNoise->set_basefrequency(parameters.perlinNoiseBaseFrequency);
        perlinNoise->set_persistence(parameters.perlinNoisePersistence);

        auto* reflectanceModel = new cielimMessage::ReflectanceModel();
        reflectanceModel->set_brdfmodel(std::string{parameters.brdf});
        reflectanceModel->set_isotropicscattering(parameters.isotropicScattering);
        for (int i = 0; i < MAX_PARAMETER_LENGTH; ++i) {
            reflectanceModel->add_reflectanceparameters(parameters.reflectanceParameters[i]);
        }

        auto* meshModel = new cielimMessage::MeshModel();
        meshModel->set_meanradius(parameters.meanRadius);
        meshModel->set_geometricalbedo(parameters.geometricAlbedo);
        meshModel->set_allocated_perlinnoise(perlinNoise);
        meshModel->set_allocated_refmodel(reflectanceModel);
        for (int i = 0; i < 3; ++i) {
            meshModel->add_principalaxisdistortion(parameters.principalAxisDistortion[i]);
            meshModel->add_inertialtobodymrp(parameters.sigma_BN[i]);
        }
        meshModel->set_proceduralrocks(parameters.proceduralRocks);
        meshModel->set_shapemodel(parameters.shapeModel);
        celestialBody->set_allocated_model(meshModel);
    }
}

void CielimImageGenerator::addCamera(cielimMessage::CielimMessage &message, CameraModelMsgPayload const &camera) const {
    auto* model = new cielimMessage::CameraModel();
    auto* lensModel = new cielimMessage::LensModel();
    auto* sensorModel = new cielimMessage::SensorModel();
    auto* quantumEfficiency = new cielimMessage::QuantumEfficiency();
    auto* dataFormat = new cielimMessage::ImageFormat();

    model->set_cameraid(camera.cameraId);
    model->set_parentname(camera.parentName);
    for (int j = 0; j < 3; j++) {
        model->add_bodyframetocameramrp(camera.bodyToCameraMrp[j]);
        model->add_camerapositioninbody(camera.cameraBodyFramePosition[j]);
    }

    for (int j = 0; j < 2; j++) {
        sensorModel->add_resolution(camera.resolution[j]);
        lensModel->add_fieldofview(camera.fieldOfView[j]);
    }

    lensModel->set_focallength(camera.focalLength);
    lensModel->set_pointspreadfunction(camera.gaussianPointSpreadFunction);
    lensModel->set_apertureradius(camera.apertureRadius);
    for (int j = 0; j < MAX_POLY_COEFF; j++) {
        lensModel->add_horizontalvignetting(camera.horizontalVignetting[j]);
        lensModel->add_verticalvignetting(camera.verticalVignetting[j]);
    }
    // The single lens transmission is replicated across the three wavelength sample points.
    lensModel->set_transmission1(camera.transmission);
    lensModel->set_transmission2(camera.transmission);
    lensModel->set_transmission3(camera.transmission);
    // distortion[] maps positionally onto the radial (k1, k2, k3) and tangential (p1, p2) terms.
    lensModel->set_distortionk1(camera.distortion[0]);
    lensModel->set_distortionk2(camera.distortion[1]);
    lensModel->set_distortionk3(camera.distortion[2]);
    lensModel->set_distortionp1(camera.distortion[3]);
    lensModel->set_distortionp2(camera.distortion[4]);

    sensorModel->set_renderrate(camera.renderRate);
    sensorModel->set_exposuretime(camera.exposureTime);
    sensorModel->set_readnoise(camera.readNoise);
    sensorModel->set_shotnoise(camera.shotNoise);
    sensorModel->set_darkcurrent(camera.darkCurrent);
    sensorModel->set_systemgain(camera.systemGain);
    sensorModel->set_sensorwidth(camera.sensorWidth);
    sensorModel->set_sensorheight(camera.sensorHeight);
    sensorModel->set_fullwellcapacity(camera.fullWellCapacity);
    sensorModel->set_gamma(camera.gammaCorrection);
    sensorModel->set_darkcurrentpattern(camera.darkCurrentPattern);
    sensorModel->set_darkcurrentstddeviation(camera.darkCurrentStdDeviation);
    sensorModel->set_isgrayscale(camera.isGrayscale);
    sensorModel->set_pixeldefectpattern(camera.pixelDefectPattern);
    sensorModel->set_stuckpixelrate(camera.stuckPixelRate);
    sensorModel->set_deadpixelrate(camera.deadPixelRate);

    quantumEfficiency->set_integrationweightfactor(camera.integrationWeightFactor);
    quantumEfficiency->set_redvalue1(camera.redQuantumEfficiency[0]);
    quantumEfficiency->set_redvalue2(camera.redQuantumEfficiency[1]);
    quantumEfficiency->set_redvalue3(camera.redQuantumEfficiency[2]);
    quantumEfficiency->set_greenvalue1(camera.greenQuantumEfficiency[0]);
    quantumEfficiency->set_greenvalue2(camera.greenQuantumEfficiency[1]);
    quantumEfficiency->set_greenvalue3(camera.greenQuantumEfficiency[2]);
    quantumEfficiency->set_bluevalue1(camera.blueQuantumEfficiency[0]);
    quantumEfficiency->set_bluevalue2(camera.blueQuantumEfficiency[1]);
    quantumEfficiency->set_bluevalue3(camera.blueQuantumEfficiency[2]);
    sensorModel->set_allocated_qecurve(quantumEfficiency);

    if (std::string{camera.imageFormat} == "RAW") {
        switch (camera.bitDepth) {
        case 12: dataFormat->set_format(cielimMessage::ImageFormat_Format_RAW_12); break;
        case 16: dataFormat->set_format(cielimMessage::ImageFormat_Format_RAW_16); break;
        default: dataFormat->set_format(cielimMessage::ImageFormat_Format_RAW_8); break;
        }
    } else {
        dataFormat->set_format(cielimMessage::ImageFormat_Format_PNG);
    }

    model->set_allocated_lensmodel(lensModel);
    model->set_allocated_sensormodel(sensorModel);
    model->set_allocated_imageformat(dataFormat);

    if (this->imageDiagnosticsInMsg.isLinked() && this->imageDiagnosticsMessageStatus.dataFresh) {
        auto* areaOfInterest = new cielimMessage::AreaOfInterest();
        areaOfInterest->set_centerx(this->imageDiagnosticsPayload.areaOfInterestCenter[0]);
        areaOfInterest->set_centery(this->imageDiagnosticsPayload.areaOfInterestCenter[1]);
        areaOfInterest->set_width(this->imageDiagnosticsPayload.areaOfInterestWidthHeight[0]);
        areaOfInterest->set_height(this->imageDiagnosticsPayload.areaOfInterestWidthHeight[1]);
        areaOfInterest->set_threshold(this->imageDiagnosticsPayload.threshold);
        model->set_allocated_areaofinterest(areaOfInterest);
    }

    message.set_allocated_camera(model);
}

void CielimImageGenerator::addRendering(cielimMessage::CielimMessage &message) const {
    if (!this->cameraRenderingInMsg.isLinked() || !this->cameraRenderingMessageStatus.dataFresh) { return; }
    CameraRenderingMsgPayload const &settings = this->cameraRenderingPayload;

    auto* rendering = new cielimMessage::RenderingModel();
    rendering->set_wavelength1(settings.wavelengths[0]);
    rendering->set_wavelength2(settings.wavelengths[1]);
    rendering->set_wavelength3(settings.wavelengths[2]);
    rendering->set_cosmicraystddeviation(settings.cosmicRayStdDeviation);

    auto* strayLightModel = new cielimMessage::StrayLightModel();
    strayLightModel->set_enabled(settings.strayLightEnabled);
    strayLightModel->set_coresize(settings.strayLightCoreSize);
    strayLightModel->set_ghostsize(settings.strayLightGhostSize);
    strayLightModel->set_ghosttransmittance(settings.strayLightGhostTransmittance);
    strayLightModel->set_ghost1relativesize(settings.strayLightGhost1RelativeSize);
    strayLightModel->set_ghost2relativesize(settings.strayLightGhost2RelativeSize);
    strayLightModel->set_ghost3relativesize(settings.strayLightGhost3RelativeSize);
    strayLightModel->set_ghost4relativesize(settings.strayLightGhost4RelativeSize);
    strayLightModel->set_ghostbrightnesssizeexponent(settings.strayLightGhostBrightnessSizeExponent);
    strayLightModel->set_coronafalloffexponent(settings.strayLightCoronaFalloffExponent);
    strayLightModel->set_coronaintensity(settings.strayLightCoronaIntensity);
    strayLightModel->set_baffleshieldangle(settings.strayLightBaffleShieldAngle);
    strayLightModel->set_intensity(settings.strayLightIntensity);
    strayLightModel->set_numrays(settings.strayLightNumRays);
    strayLightModel->set_raysharpness(settings.strayLightRaySharpness);
    strayLightModel->set_rayweight(settings.strayLightRayWeight);
    rendering->set_allocated_straylightmodel(strayLightModel);

    rendering->set_starfield(settings.starField);
    rendering->set_rendering(settings.rendering);
    rendering->set_enablesmear(settings.smear);
    message.set_allocated_renderparameters(rendering);
}

ClosedLoopMode CielimImageGenerator::getOpNavMode() const {
    return this->opNavMode;
}

void CielimImageGenerator::setOpNavMode(ClosedLoopMode mode) {
    this->opNavMode = mode;
}

void CielimImageGenerator::setPortNumber(std::string port) {
    this->connector.setComPortNumber(port);
}

int64_t CielimImageGenerator::getFrameNumber() const {
    return this->frameNumber;
}

void CielimImageGenerator::setSaveFile(std::string const &pathAndFilename) {
    assert(!pathAndFilename.empty());
    this->protoFilename = pathAndFilename;
    this->saveFile = true;
}

std::string CielimImageGenerator::getSaveFilename() const {
    return this->protoFilename;
}

void CielimImageGenerator::closeProtobufFile() {
    this->outputStream.close();
}

void CielimImageGenerator::setLiveStream(bool liveStreaming) {
    this->liveStream = liveStreaming;
}

void CielimImageGenerator::addCelestialBody(SpiceBody const &celestialBody) {
    this->celestialBodiesList.push_back(celestialBody);
}

std::vector<SpiceBody> CielimImageGenerator::getCelestialBodies() const {
    return this->celestialBodiesList;
}
