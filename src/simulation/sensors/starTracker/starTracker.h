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

/*! @brief Star tracker sensor model. The module adds an attitude error to the spacecraft attitude. A Gauss-Markov
    random walk that has limits supplies the attitude error. The module writes the sensed attitude and angular velocity
    of the case frame. */
class StarTracker : public SysModel {
public:
    /*! Reads the spacecraft attitude, adds the attitude error, and writes the sensor output.
        @param currentSimNanos [ns] The simulation time */
    void updateState(uint64_t currentSimNanos) override;

    /*! Applies the settings to the error model and sets the module to its initial state.
        @param currentSimNanos [ns] The simulation time */
    void reset(uint64_t currentSimNanos) override;

    /*! Sets the direction cosine matrix from the body frame to the case frame.
        @param dcm_CB The direction cosine matrix */
    void setDcmCB(Eigen::Matrix3d const &dcm_CB);

    /*! Sets the matrix square root of the attitude error covariance.
        @param PMatrix The matrix square root */
    void setPMatrix(Eigen::Matrix3d const &PMatrix);

    /*! Sets the 3-sigma limits of the attitude error random walk.
        @param walkBounds [rad] The limits */
    void setWalkBounds(Eigen::Vector3d const &walkBounds);

    /*! @return The direction cosine matrix from the body frame to the case frame */
    Eigen::Matrix3d const &getDcmCB() const;

    /*! @return The matrix square root of the attitude error covariance */
    Eigen::Matrix3d const &getPMatrix() const;

    /*! @return [rad] The 3-sigma limits of the attitude error random walk */
    Eigen::Vector3d const &getWalkBounds() const;

    ReadFunctor<SCStatesMsgPayload> scStateInMsg;  //!< Spacecraft state input message
    Message<STSensorMsgPayload> sensorOutMsg;      //!< Sensed attitude and angular velocity output message

private:
    /*! Calculates the next state of the error model.
        @return [rad] The attitude error as a principal rotation vector */
    Eigen::Vector3d computeSensorErrors();

    /*! Adds the attitude error to the body attitude.
        @param sigma_BN The body attitude MRP
        @param navErrors [rad] The attitude error as a principal rotation vector
        @return The sensed body attitude MRP */
    static Eigen::Vector3d applySensorErrors(Eigen::Vector3d const &sigma_BN, Eigen::Vector3d const &navErrors);

    /*! @param sigma_BN The body attitude MRP
        @return The quaternion from the inertial frame to the case frame */
    Eigen::Vector4d computeQuaternion(Eigen::Vector3d const &sigma_BN) const;

    /*! Calculates the angular velocity of the case frame from the difference between the new and the previous
        sensed quaternions.
        @param beta_CN The new sensed quaternion
        @param currentSimNanos [ns] The simulation time
        @return [rad/s] The angular velocity of the case frame, in case frame components */
    Eigen::Vector3d computeAngularVelocity(Eigen::Vector4d const &beta_CN, uint64_t currentSimNanos) const;

    /*! Writes the sensed quaternion and angular velocity to the output message.
        @param beta_CN The sensed quaternion
        @param omega_CN_C [rad/s] The angular velocity of the case frame
        @param currentSimNanos [ns] The simulation time */
    void
    writeOutputMessages(Eigen::Vector4d const &beta_CN, Eigen::Vector3d const &omega_CN_C, uint64_t currentSimNanos);

    Eigen::Matrix3d PMatrix{Eigen::Matrix3d::Zero()};     //!< Matrix square root of the attitude error covariance
    Eigen::Vector3d walkBounds{Eigen::Vector3d::Zero()};  //!< [rad] 3-sigma limits of the attitude error random walk
    Eigen::Matrix3d dcm_CB{
        Eigen::Matrix3d::Identity()
    };                                  //!< Direction cosine matrix from the body frame to the case frame
    STSensorMsgPayload sensedValues{};  //!< Previous sensor output
    GaussMarkov<3> errorModel;          //!< Gauss-Markov model of the attitude error
    uint64_t previousSimTime = 0;       //!< [ns] Simulation time of the previous update
};

#endif
