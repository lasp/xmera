// SPDX-License-Identifier: ISC
// Copyright (c) 2016, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2025, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include "starTracker.h"

#include <architecture/utilities/eigenSupport.h>
#include <architecture/utilities/logging.h>
#include <architecture/utilities/macroDefinitions.h>
#include <architecture/utilities/rigidBodyKinematics.hpp>

/*! This method is used to reset the module.
 @param currentSimNanos The current simulation time from the architecture
 @return void */
void StarTracker::reset(uint64_t currentSimNanos) {
    // check if input message has not been included
    if (!this->scStateInMsg.isLinked()) {
        xmera::logging::get(this->modelTag)->error("starTracker.scStateInMsg was not linked.");
    }

    // A new error model also clears the cached sample of the normal distribution
    this->errorModel = GaussMarkov<3>(this->RNGSeed);
    this->errorModel.setPropMatrix(Eigen::Matrix3d::Identity());
    this->errorModel.setNoiseMatrix(this->PMatrix);
    this->errorModel.setUpperBounds(this->walkBounds);

    this->sensedValues = {};
    this->previousSimTime = currentSimNanos;
}

/*!
   compute sensor errors
 */
Eigen::Vector3d StarTracker::computeSensorErrors() {
    this->errorModel.computeNextState();
    return this->errorModel.getCurrentState();
}

/*!
   apply sensor errors
 */
Eigen::Vector3d StarTracker::applySensorErrors(Eigen::Vector3d const &sigma_BN, Eigen::Vector3d const &navErrors) {
    return addMrp(sigma_BN, prvToMrp(navErrors));
}

/*!
    compute quaternion from MRPs
    @param sigma_BN
    @return beta_CN
 */
Eigen::Vector4d StarTracker::computeQuaternion(Eigen::Vector3d const &sigma_BN) const {
    Eigen::Matrix3d const dcm_BN = mrpToDcm(sigma_BN);     // inertial to body frame
    Eigen::Matrix3d const dcm_CN = this->dcm_CB * dcm_BN;  // inertial to case frame
    return dcmToEp(dcm_CN);
}

/*!
    compute platform angular velocity from the current and the previous sensed quaternions
 */
Eigen::Vector3d
StarTracker::computeAngularVelocity(Eigen::Vector4d const &beta_CN, uint64_t const currentSimNanos) const {
    // The last output holds the previous sensed quaternion
    Eigen::Vector4d const betaPrevious_CN = cArrayToEigenVector(this->sensedValues.qInrtl2Case);

    // Determine betaDot_CN
    Eigen::Vector4d betaDot_CN = Eigen::Vector4d::Zero();
    if (currentSimNanos != this->previousSimTime) {
        double const dt = (currentSimNanos - this->previousSimTime) * NANO2SEC;
        betaDot_CN = (beta_CN - betaPrevious_CN) / dt;
    }

    Eigen::Matrix<double, 3, 4> const bInv = binvEp(beta_CN);
    return 2 * bInv * betaDot_CN;
}

/*!
    write output messages
 */
void StarTracker::writeOutputMessages(
    Eigen::Vector4d const &beta_CN,
    Eigen::Vector3d const &omega_CN_C,
    uint64_t const currentSimNanos
) {
    this->sensedValues.timeTag = currentSimNanos * NANO2SEC;
    eigenVectorToCArray(beta_CN, this->sensedValues.qInrtl2Case);
    eigenVectorToCArray(omega_CN_C, this->sensedValues.omega_CN_C);
    this->sensorOutMsg.write(this->sensedValues, this->moduleID, currentSimNanos);
}

/*!
    update module states
 */
void StarTracker::updateState(uint64_t const currentSimNanos) {
    SCStatesMsgPayload const &scState = this->scStateInMsg();
    Eigen::Vector3d const navErrors = this->computeSensorErrors();
    Eigen::Vector3d const sigmaSensed_BN = applySensorErrors(cArrayToEigenVector(scState.sigma_BN), navErrors);
    Eigen::Vector4d const beta_CN = this->computeQuaternion(sigmaSensed_BN);
    Eigen::Vector3d const omega_CN_C = this->computeAngularVelocity(beta_CN, currentSimNanos);
    this->writeOutputMessages(beta_CN, omega_CN_C, currentSimNanos);
    this->previousSimTime = currentSimNanos;
}

/*! Setter method for dcm_CB.
 @return void
 @param dcm_CB
*/
void StarTracker::setDcmCB(Eigen::Matrix3d const &dcm_CB) {
    this->dcm_CB = dcm_CB;
}

/*! Setter method for PMatrix.
 @return void
 @param PMatrix
*/
void StarTracker::setPMatrix(Eigen::Matrix3d const &PMatrix) {
    this->PMatrix = PMatrix;
}

/*! Setter method for walkBounds.
 @return void
 @param walkBounds
*/
void StarTracker::setWalkBounds(Eigen::Vector3d const &walkBounds) {
    this->walkBounds = walkBounds;
}

/*! Getter method for dcm_CB.
 @return const Eigen::Matrix3d
*/
Eigen::Matrix3d const &StarTracker::getDcmCB() const {
    return this->dcm_CB;
}

/*! Getter method for PMatrix.
 @return const Eigen::Matrix3d
*/
Eigen::Matrix3d const &StarTracker::getPMatrix() const {
    return this->PMatrix;
}

/*! Getter method for walkBounds.
 @return const Eigen::Vector3d
*/
Eigen::Vector3d const &StarTracker::getWalkBounds() const {
    return this->walkBounds;
}
