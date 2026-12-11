// SPDX-License-Identifier: ISC
// Copyright (c) 2016, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2025, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#ifndef STAR_TRACKER_H
#define STAR_TRACKER_H

#include <architecture/_GeneralModuleFiles/sys_model.h>
#include <architecture/messaging/messaging.h>
#include <architecture/msgPayloadDef/SCStatesMsgPayload.h>
#include <architecture/msgPayloadDef/STSensorMsgPayload.h>
#include <architecture/utilities/eigenMRP.h>
#include <architecture/utilities/gauss_markov.h>
#include <architecture/utilities/macroDefinitions.h>

#include <Eigen/Dense>
#include <vector>

/*! @brief star tracker class */
class StarTracker : public SysModel {
public:
    void updateState(uint64_t currentSimNanos) override;
    void reset(uint64_t currentSimNanos) override;
    void readInputMessages();
    void writeOutputMessages(uint64_t currentSimNanos);
    void computeSensorErrors();
    void applySensorErrors();
    void computeTrueOutput();
    void computeQuaternion(Eigen::Vector3d const* sigma, STSensorMsgPayload* sensorValue) const;
    void computeAngularVelocity(uint64_t currentSimNanos);
    void setDcmCB(Eigen::Matrix3d const &dcm_CB);
    void setPMatrix(Eigen::Matrix3d const &PMatrix);
    void setWalkBounds(Eigen::Vector3d const &walkBounds);
    Eigen::Matrix3d const &getDcmCB() const;
    Eigen::Matrix3d const &getPMatrix() const;
    Eigen::Vector3d const &getWalkBounds() const;

    ReadFunctor<SCStatesMsgPayload> scStateInMsg;  //!< Sc input state message
    Message<STSensorMsgPayload> sensorOutMsg;      //!< Sensor output state message


private:
    uint64_t sensorTimeTag = 0;                           //!< [ns] Current time tag for sensor out
    Eigen::Matrix3d PMatrix{Eigen::Matrix3d::Zero()};     //!< Matrix square root of the error covariance
    Eigen::Vector3d walkBounds{Eigen::Vector3d::Zero()};  //!< "3-sigma" errors to permit for states
    Eigen::Vector3d navErrors{Eigen::Vector3d::Zero()};   //!< Current navigation errors applied to truth
    Eigen::Matrix3d dcm_CB{Eigen::Matrix3d::Identity()};  //!< Transformation matrix from body to case
    STSensorMsgPayload trueValues{};                      //!< Total measurement without perturbations
    STSensorMsgPayload sensedValues{};                    //!< Total measurement including perturbations
    Eigen::Vector3d mrpErrors{Eigen::Vector3d::Zero()};   //!< Errors to apply to the input MRP set
    SCStatesMsgPayload scState{};                      //!< Module variable where the input State Data message is stored
    Eigen::Matrix3d AMatrix{Eigen::Matrix3d::Zero()};  //!< AMatrix that we use for error propagation
    GaussMarkov<3> errorModel;                         //!< Gauss-markov error states
    uint64_t previousSimTime = 0;                      //!< [ns] Previous sim time
    Eigen::Vector4d betaPrevious_CN{
        1.0,
        0.0,
        0.0,
        0.0
    };  //!< Previous sensed quaternion from inertial to platform case frame
};

#endif
