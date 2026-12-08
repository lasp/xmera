// SPDX-License-Identifier: ISC
// Copyright (c) 2020, Autonomous Vehicle System Lab, University of Colorado at Boulder
// Copyright (c) 2025, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include "GravityGradientEffector.h"

#include <architecture/utilities/astroConstants.h>
#include <architecture/utilities/linearAlgebra.h>
#include <architecture/utilities/logging.h>

#include <iostream>

GravityGradientEffector::GravityGradientEffector() {
    return;
}

/*! The destructor.*/
GravityGradientEffector::~GravityGradientEffector() {
    return;
}

/*! This method is used to set the effector, and check same module variables
@return void
*/
void GravityGradientEffector::reset(uint64_t currentSimNanos) {
    /* zero the effector output forces and torques */
    this->forceExternal_B.fill(0.0);
    this->torqueExternalPntB_B.fill(0.0);
    this->forceExternal_N.fill(0.0);

    if (this->planetPropertyNames.size() == 0) {
        xmera::logging::get(this->modelTag)
            ->error("planetPropertyNames array is empty, you must specify at least one planet using addPlanetName().");
    }

    /* empty the vector of planet state pointers */
    static_cast<void>(this->r_PN_N.empty());
    static_cast<void>(this->muPlanet.empty());

    return;
}

/*! This method adds planet names to a vector.
 @param planetName The planet name
 @return void
 */
void GravityGradientEffector::addPlanetName(std::string planetName) {
    this->planetPropertyNames.push_back(planetName);

    return;
}

/*! Write the gravity gradient torque output message.
@return void
 */
void GravityGradientEffector::WriteOutputMessages(uint64_t CurrentClock) {
    GravityGradientMsgPayload outMsg;
    eigenVectorToCArray(this->torqueExternalPntB_B, outMsg.gravityGradientTorque_B);
    this->gravityGradientOutMsg.write(outMsg, this->moduleID, CurrentClock);

    return;
}

/*! This method is used to link the gravity gradient effector to the hub position, inertia tensor and center of mass
 vector.
 @return void
 */

void GravityGradientEffector::linkInStates(DynParamManager &states) {
    this->hubSigma = states.getStateObject("hubSigma");
    this->r_BN_N = states.getStateObject("hubPosition");
    this->ISCPntB_B = states.getPropertyReference("inertiaSC");
    this->c_B = states.getPropertyReference("centerOfMassSC");
    this->m_SC = states.getPropertyReference("m_SC");

    std::vector<std::string>::iterator name;
    for (name = this->planetPropertyNames.begin(); name != this->planetPropertyNames.end(); name++) {
        this->r_PN_N.push_back(states.getPropertyReference(*name + ".r_PN_N"));
        this->muPlanet.push_back(states.getPropertyReference(*name + ".mu"));
    }
}

/*! This method computes the body forces and torques for the gravity gradient effector.
 */
void GravityGradientEffector::computeForceTorque(double integTime, double timeStep) {
    // Zero out the force/torque values to begin with
    this->torqueExternalPntB_B.setZero();

    /* compute DCN [BN] */
    Eigen::MRPd sigmaBN;
    sigmaBN = (Eigen::Vector3d) this->hubSigma->getState();
    Eigen::Matrix3d dcm_BN = sigmaBN.toRotationMatrix().transpose();

    /* evaluate inertia tensor about center of mass */
    Eigen::Matrix3d ISCPntC_B;
    Eigen::Vector3d const c_B = *this->c_B;
    Eigen::Matrix3d cTilde;
    cTilde = eigenTilde(c_B);
    ISCPntC_B = *this->ISCPntB_B - (*this->m_SC)(0, 0) * cTilde * cTilde.transpose();

    std::vector<std::string>::iterator it;
    int c = 0;
    for (it = this->planetPropertyNames.begin(); it != this->planetPropertyNames.end(); it++) {
        double mu = (*this->muPlanet[c])(0, 0); /* in m^3/s^2 */

        /* determine spacecraft CM position relative to planet */
        Eigen::Vector3d r_CP_N = this->r_BN_N->getState() + dcm_BN.transpose() * c_B - *(this->r_PN_N[c]);

        /* find orbit radius */
        double rMag = r_CP_N.norm();

        /* compute normalized position vector in B frame */
        Eigen::Vector3d rHat_B = dcm_BN * r_CP_N.normalized();

        /* compute gravity gradient torque */
        Eigen::Vector3d ggTorque;
        ggTorque = 3.0 * mu / rMag / rMag / rMag * (ISCPntC_B * rHat_B);
        ggTorque = rHat_B.cross(ggTorque);

        /* sum up all gravity gradient contributions */
        this->torqueExternalPntB_B += ggTorque;
        c++;
    }

    return;
}

/*! This method is called once per BSK update cycle.  It writes out a msg of the
    evaluated gravity gradient torque.
 @return void
 @param currentSimNanos The current simulation time in nanoseconds
 */
void GravityGradientEffector::updateState(uint64_t currentSimNanos) {
    this->WriteOutputMessages(currentSimNanos);
    return;
}
