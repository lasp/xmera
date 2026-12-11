// SPDX-License-Identifier: ISC
// Copyright (c) 2016, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2025, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#ifndef STAR_TRACKER_H
#define STAR_TRACKER_H

#include <architecture/_GeneralModuleFiles/sys_model.h>
#include <architecture/messaging/messaging.h>
#include <architecture/msgPayloadDef/SCStatesMsgPayload.h>
#include <architecture/msgPayloadDef/STSensorMsgPayload.h>
#include <architecture/utilities/gauss_markov.h>

#include <Eigen/Dense>

/*! @brief star tracker class */
class StarTracker : public SysModel {
public:
    void updateState(uint64_t currentSimNanos) override;
    void reset(uint64_t currentSimNanos) override;
    void
    writeOutputMessages(Eigen::Vector4d const &beta_CN, Eigen::Vector3d const &omega_CN_C, uint64_t currentSimNanos);
    Eigen::Vector3d computeSensorErrors();
    static Eigen::Vector3d applySensorErrors(Eigen::Vector3d const &sigma_BN, Eigen::Vector3d const &navErrors);
    Eigen::Vector4d computeQuaternion(Eigen::Vector3d const &sigma_BN) const;
    Eigen::Vector3d computeAngularVelocity(Eigen::Vector4d const &beta_CN, uint64_t currentSimNanos) const;
    void setDcmCB(Eigen::Matrix3d const &dcm_CB);
    void setPMatrix(Eigen::Matrix3d const &PMatrix);
    void setWalkBounds(Eigen::Vector3d const &walkBounds);
    Eigen::Matrix3d const &getDcmCB() const;
    Eigen::Matrix3d const &getPMatrix() const;
    Eigen::Vector3d const &getWalkBounds() const;

    ReadFunctor<SCStatesMsgPayload> scStateInMsg;  //!< Sc input state message
    Message<STSensorMsgPayload> sensorOutMsg;      //!< Sensor output state message


private:
    Eigen::Matrix3d PMatrix{Eigen::Matrix3d::Zero()};     //!< Matrix square root of the error covariance
    Eigen::Vector3d walkBounds{Eigen::Vector3d::Zero()};  //!< "3-sigma" errors to permit for states
    Eigen::Matrix3d dcm_CB{Eigen::Matrix3d::Identity()};  //!< Transformation matrix from body to case
    STSensorMsgPayload sensedValues{};                    //!< Total measurement including perturbations
    GaussMarkov<3> errorModel;                            //!< Gauss-markov error states
    uint64_t previousSimTime = 0;                         //!< [ns] Previous sim time
};

#endif
