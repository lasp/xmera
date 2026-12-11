// SPDX-License-Identifier: ISC
// Copyright (c) 2025, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#ifndef STAR_TRACKER_TEST_HELPERS_HPP
#define STAR_TRACKER_TEST_HELPERS_HPP

#include "starTracker.h"
#include <architecture/messaging/messaging.h>
#include <architecture/msgPayloadDef/SCStatesMsgPayload.h>
#include <architecture/utilities/astroConstants.h>
#include <architecture/utilities/macroDefinitions.h>
#include <architecture/utilities/rigidBodyKinematics.hpp>

#include <cstdint>
#include <Eigen/Dense>
#include <vector>

namespace sttest {
    constexpr double kDtSec = 0.1;
    inline uint64_t const kDtNanos = static_cast<uint64_t>(kDtSec * SEC2NANO);

    //! One recorded star-tracker output sample.
    struct StSample {
        uint64_t timeNanos;
        Eigen::Vector4d beta_CN;     //!< qInrtl2Case, scalar-first (canonical, positive-scalar)
        Eigen::Vector3d omega_CN_C;  //!< [rad/s]
    };

    //! Drive the StarTracker through a sequence of body-frame MRP attitudes, one per 0.1 s step,
    //! recording the published sensor output at each step (including the initial t = 0 sample,
    //! where previousSimTime == 0 forces omega = 0 — matching the Python sim harness).
    inline std::vector<StSample> drive(StarTracker &st, std::vector<Eigen::Vector3d> const &sigmaBnSeq) {
        Message<SCStatesMsgPayload> scStateMsg;
        st.scStateInMsg.subscribeTo(&scStateMsg);
        ReadFunctor<STSensorMsgPayload> out = st.sensorOutMsg.addSubscriber();

        st.reset(0);

        std::vector<StSample> samples;
        samples.reserve(sigmaBnSeq.size());
        for (size_t i = 0; i < sigmaBnSeq.size(); ++i) {
            uint64_t const t = static_cast<uint64_t>(i) * kDtNanos;

            SCStatesMsgPayload state{};
            for (int k = 0; k < 3; ++k) { state.sigma_BN[k] = sigmaBnSeq[i](k); }
            scStateMsg.write(state, 0, t);

            st.updateState(t);

            STSensorMsgPayload const &o = out();
            samples.push_back(
                StSample{
                    t,
                    Eigen::Vector4d(o.qInrtl2Case[0], o.qInrtl2Case[1], o.qInrtl2Case[2], o.qInrtl2Case[3]),
                    Eigen::Vector3d(o.omega_CN_C[0], o.omega_CN_C[1], o.omega_CN_C[2])
                }
            );
        }
        return samples;
    }

    //! Reference angular velocity [deg/s] recomputed from the recorded quaternions by finite
    //! difference. The first sample is zero.
    inline std::vector<Eigen::Vector3d> omegaTruthDeg(std::vector<StSample> const &s) {
        std::vector<Eigen::Vector3d> truth(s.size(), Eigen::Vector3d::Zero());
        for (size_t i = 1; i < s.size(); ++i) {
            double const dt = static_cast<double>(s[i].timeNanos - s[i - 1].timeNanos) * NANO2SEC;
            Eigen::Vector4d const betaDot = (s[i].beta_CN - s[i - 1].beta_CN) / dt;
            truth[i] = (2.0 * binvEp(s[i].beta_CN) * betaDot) * R2D;
        }
        return truth;
    }

    //! Build a sequence of body MRP attitudes from a list of principal-rotation angles [deg]
    //! about a fixed axis.
    inline std::vector<Eigen::Vector3d>
    sigmaBnFromAngles(std::vector<double> const &anglesDeg, Eigen::Vector3d const &axis) {
        std::vector<Eigen::Vector3d> seq;
        seq.reserve(anglesDeg.size());
        for (double const a : anglesDeg) { seq.push_back(prvToMrp(Eigen::Vector3d((a * D2R) * axis))); }
        return seq;
    }

    //! Convert a recorded (canonical) quaternion to a principal rotation vector, returning zero
    //! for the identity quaternion (mirrors the Python test's EP2PRV handling).
    inline Eigen::Vector3d prvFromBeta(Eigen::Vector4d const &beta) {
        if ((beta - Eigen::Vector4d(1.0, 0.0, 0.0, 0.0)).norm() < 1e-12) { return Eigen::Vector3d::Zero(); }
        return epToPrv(beta);
    }
}  // namespace sttest

#endif  // STAR_TRACKER_TEST_HELPERS_HPP
