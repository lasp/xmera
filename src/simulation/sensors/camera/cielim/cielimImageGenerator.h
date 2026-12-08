// SPDX-License-Identifier: ISC
// Copyright (c) 2019, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2024, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#ifndef CIELIM_IMAGE_GENERATOR_H
#define CIELIM_IMAGE_GENERATOR_H

#include "cielimMessage.pb.h"
#include "zmqConnector.h"
#include <architecture/messaging/messaging.h>
#include <architecture/msgPayloadDef/CameraModelMsgPayload.h>
#include <architecture/msgPayloadDef/CameraRenderingMsgPayload.h>
#include <architecture/msgPayloadDef/CelestialBodyParametersMsgPayload.h>
#include <architecture/msgPayloadDef/EpochMsgPayload.h>
#include <architecture/msgPayloadDef/ImageDiagnosticsPayload.h>
#include <architecture/msgPayloadDef/SCStatesMsgPayload.h>
#include <architecture/msgPayloadDef/SpicePlanetStateMsgPayload.h>

#include <simulation/sensors/camera/imageGenerator.h>

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

enum class ClosedLoopMode { OPEN_LOOP = 0, ALL_FRAMES = 1, REQUESTED_FRAMES = 2 };

/*! @brief Freshness of an input message between two reads */
class MessageStatus {
public:
    uint64_t lastTimeTag = UINT64_MAX;  //!< [ns] The previous read time-tag for msg
    bool dataFresh = false;             //!< [-] Flag indicating that new data has been read
};

/*! @brief A celestial body rendered by Cielim */
class SpiceBody {
public:
    std::string name{};                                                           //!< [-] celestial body name
    ReadFunctor<SpicePlanetStateMsgPayload> spiceStateMessage{};                  //!< [-] celestial body state msg
    SpicePlanetStateMsgPayload spiceStatePayload{};                               //!< [-] celestial body state
    ReadFunctor<CelestialBodyParametersMsgPayload> celestialParametersMessage{};  //!< [-] body parameters msg
    CelestialBodyParametersMsgPayload celestialParametersPayload{};               //!< [-] body parameters
    bool isCentralBody = false;                                                   //!< [-] central body flag
};

/*! @brief Renders camera images with Cielim over ZMQ and protobuf */
class CielimImageGenerator : public ImageGenerator {
public:
    void reset(uint64_t currentSimNanos) override;
    void update(CameraModelMsgPayload const &camera, uint64_t currentSimNanos, bool imageDue) override;
    std::optional<RenderedImage> requestImage(CameraModelMsgPayload const &camera, uint64_t currentSimNanos) override;

    void setOpNavMode(ClosedLoopMode mode);
    ClosedLoopMode getOpNavMode() const;
    int64_t getFrameNumber() const;
    void setSaveFile(std::string const &pathAndFilename);
    std::string getSaveFilename() const;
    void closeProtobufFile();
    void setLiveStream(bool liveStreaming);
    void setPortNumber(std::string port);
    void addCelestialBody(SpiceBody const &celestialBody);
    std::vector<SpiceBody> getCelestialBodies() const;

    ReadFunctor<SCStatesMsgPayload> spacecraftInMsg;              //!< spacecraft carrying the camera
    ReadFunctor<EpochMsgPayload> epochInMsg;                      //!< simulation epoch date/time
    ReadFunctor<CameraRenderingMsgPayload> cameraRenderingInMsg;  //!< rendering settings
    ReadFunctor<ImageDiagnosticsPayload> imageDiagnosticsInMsg;   //!< area of interest for the image diagnostics

private:
    void readMessages();
    void addCelestialBodies(cielimMessage::CielimMessage &message);
    void addCamera(cielimMessage::CielimMessage &message, CameraModelMsgPayload const &camera) const;
    void addRendering(cielimMessage::CielimMessage &message) const;

    bool saveFile{false};    //!< Save the protobuf stream to protoFilename
    bool liveStream{false};  //!< Stream every frame to Cielim
    ZmqConnector connector{};
    ClosedLoopMode opNavMode{ClosedLoopMode::ALL_FRAMES};  //!< Coupling between the simulation and Cielim
    int64_t frameNumber{-1};                               //!< Number of frames sent to Cielim
    bool sceneSent{false};                                 //!< The scene was sent to Cielim in this time step

    SCStatesMsgPayload spacecraftPayload{};
    MessageStatus spacecraftMessageStatus{};
    EpochMsgPayload epochPayload{};
    MessageStatus epochMessageStatus{};
    CameraRenderingMsgPayload cameraRenderingPayload{};
    MessageStatus cameraRenderingMessageStatus{};
    ImageDiagnosticsPayload imageDiagnosticsPayload{};
    MessageStatus imageDiagnosticsMessageStatus{};

    std::vector<SpiceBody> celestialBodiesList;
    std::vector<MessageStatus> spiceBodyMessageStatus;
    std::vector<MessageStatus> celestialParametersMessageStatus;

    std::string protoFilename{};   //!< File the protobuf stream is saved to
    std::ofstream outputStream{};  //!< Output file stream opened in reset
};

#endif
