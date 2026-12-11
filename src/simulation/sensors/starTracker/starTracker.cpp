// SPDX-License-Identifier: ISC
// Copyright (c) 2016, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2025, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include "starTracker.h"

#include <architecture/utilities/eigenSupport.h>
#include <architecture/utilities/gauss_markov.h>
#include <architecture/utilities/linearAlgebra.h>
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

    this->AMatrix.setIdentity();
    this->errorModel.setPropMatrix(this->AMatrix);
    this->errorModel.setNoiseMatrix(this->PMatrix);
    this->errorModel.setRNGSeed(this->RNGSeed);
    this->errorModel.setUpperBounds(this->walkBounds);
}

/*!
    read input messages
 */
void StarTracker::readInputMessages() {
    this->scState = this->scStateInMsg();
    this->sensorTimeTag = this->scStateInMsg.timeWritten();
}

/*!
   compute sensor errors
 */
void StarTracker::computeSensorErrors() {
    this->errorModel.computeNextState();
    this->navErrors = this->errorModel.getCurrentState();
}

/*!
   apply sensor errors
 */
void StarTracker::applySensorErrors() {
    this->mrpErrors = prvToMrp(this->navErrors);

    // Save the previous sensed quaternion before computing the current sensed quaternion
    this->betaPrevious_CN = cArrayToEigenVector(this->sensedValues.qInrtl2Case);

    Eigen::Vector3d const sigmaSensed = addMrp(cArrayToEigenVector(this->scState.sigma_BN), this->mrpErrors);
    this->computeQuaternion(&sigmaSensed, &this->sensedValues);
    this->sensedValues.timeTag = this->sensorTimeTag;
}

/*!
    compute quaternion from MRPs
    @param sigma
    @param sensorValues
 */
void StarTracker::computeQuaternion(Eigen::Vector3d const* sigma, STSensorMsgPayload* sensorValues) const {
    Eigen::Matrix3d const dcm_BN = mrpToDcm(*sigma);       // inertial to body frame
    Eigen::Matrix3d const dcm_CN = this->dcm_CB * dcm_BN;  // inertial to case frame
    Eigen::Vector4d const beta_CN = dcmToEp(dcm_CN);
    eigenVectorToCArray(beta_CN, sensorValues->qInrtl2Case);
}

/*!
    compute platform angular velocity from sensed quaternions
 */
void StarTracker::computeAngularVelocity(uint64_t const currentSimNanos) {
    Eigen::Vector4d const beta_CN = cArrayToEigenVector(this->sensedValues.qInrtl2Case);

    // Determine betaDot_CN
    Eigen::Vector4d betaDot_CN = Eigen::Vector4d::Zero();
    if (currentSimNanos != this->previousSimTime) {
        double const dt = (currentSimNanos - this->previousSimTime) * NANO2SEC;
        betaDot_CN = (beta_CN - this->betaPrevious_CN) / dt;
    }

    Eigen::Matrix<double, 3, 4> const bInv = binvEp(beta_CN);
    Eigen::Vector3d const omega_CN_C = 2 * bInv * betaDot_CN;
    eigenVectorToCArray(omega_CN_C, this->sensedValues.omega_CN_C);
}

/*!
    compute true output values
 */
void StarTracker::computeTrueOutput() {
    this->trueValues.timeTag = this->sensorTimeTag;
    Eigen::Vector3d const sigma_BN = cArrayToEigenVector(this->scState.sigma_BN);
    this->computeQuaternion(&sigma_BN, &this->trueValues);
}

/*!
    write output messages
 */
void StarTracker::writeOutputMessages(uint64_t const currentSimNanos) {
    this->sensedValues.timeTag = currentSimNanos * NANO2SEC;
    this->sensorOutMsg.write(this->sensedValues, this->moduleID, currentSimNanos);
}

/*!
    update module states
 */
void StarTracker::updateState(uint64_t const currentSimNanos) {
    this->readInputMessages();
    this->computeSensorErrors();
    this->computeTrueOutput();
    this->applySensorErrors();
    this->computeAngularVelocity(currentSimNanos);
    this->writeOutputMessages(currentSimNanos);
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
