// SPDX-License-Identifier: ISC
// Copyright (c) 2025, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include "starTrackerTestHelpers.hpp"
#include <architecture/utilities/astroConstants.h>
#include <architecture/utilities/rigidBodyKinematics.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <Eigen/Dense>
#include <vector>

using sttest::drive;
using sttest::omegaTruthDeg;
using sttest::prvFromBeta;
using sttest::sigmaBnFromAngles;

//! Static attitude: published quaternion equals the canonical EP of the true case attitude.
TEST(StarTrackerTest, Basic) {
    StarTracker st;
    Eigen::Matrix3d const dcm_CB = prvToDcm(Eigen::Vector3d(0.0, 0.0, 10.0 * D2R));
    st.setDcmCB(dcm_CB);

    Eigen::Vector3d const sigma_BN(-0.390614710591786, -0.503642740963740, 0.462959869561285);
    std::vector<Eigen::Vector3d> const seq(5, sigma_BN);
    auto const samples = drive(st, seq);

    Eigen::Vector4d const betaTruth = dcmToEp(Eigen::Matrix3d(dcm_CB * mrpToDcm(sigma_BN)));
    ASSERT_FALSE(samples.empty());
    for (auto const &s : samples) {
        for (int k = 0; k < 4; ++k) { EXPECT_NEAR(s.beta_CN(k), betaTruth(k), 1e-9); }
    }
}

//! Per-sample noise: zero true attitude, only the GaussMarkov error. The PRV statistics of the
//! sensed attitude match the configured noise standard deviation.
TEST(StarTrackerTest, Noise) {
    StarTracker st;
    constexpr double noiseStd = 0.1;
    constexpr double stdCorrection = 1.5;  // GaussMarkov quirk, matches the Python test
    Eigen::Matrix3d pMatrix = Eigen::Matrix3d::Zero();
    pMatrix(0, 0) = pMatrix(1, 1) = pMatrix(2, 2) = noiseStd * stdCorrection;
    st.setPMatrix(pMatrix);
    Eigen::Vector3d walkBounds;
    walkBounds << 1e-13, 1e-13, 1e-13;
    st.setWalkBounds(walkBounds);

    std::vector<Eigen::Vector3d> const seq(10'000, Eigen::Vector3d::Zero());
    auto const samples = drive(st, seq);

    for (int k = 0; k < 3; ++k) {
        double mean = 0.0;
        for (auto const &s : samples) { mean += prvFromBeta(s.beta_CN)(k); }
        mean /= static_cast<double>(samples.size());

        double var = 0.0;
        for (auto const &s : samples) {
            double const d = prvFromBeta(s.beta_CN)(k) - mean;
            var += d * d;
        }
        double const sd = std::sqrt(var / static_cast<double>(samples.size()));

        EXPECT_LT(std::abs(mean), 0.01);
        EXPECT_LT(std::abs(sd - noiseStd), 0.01);
    }
}

//! Random-walk error stays within the configured upper bounds over a long run.
TEST(StarTrackerTest, WalkBounds) {
    StarTracker st;
    constexpr double noiseStd = 0.01;
    constexpr double stdCorrection = 1.5;
    constexpr double walkBound = 0.1;
    Eigen::Matrix3d pMatrix = Eigen::Matrix3d::Zero();
    pMatrix(0, 0) = pMatrix(1, 1) = pMatrix(2, 2) = noiseStd * stdCorrection;
    st.setPMatrix(pMatrix);
    Eigen::Vector3d walkBounds;
    walkBounds << walkBound, walkBound, walkBound;
    st.setWalkBounds(walkBounds);

    std::vector<Eigen::Vector3d> const seq(10'000, Eigen::Vector3d::Zero());
    auto const samples = drive(st, seq);

    // Every component, every sample, must stay within the bound (+3-sigma of the noise).
    double const limit = walkBound + noiseStd * 3.0;
    for (auto const &s : samples) {
        Eigen::Vector3d const prv = prvFromBeta(s.beta_CN);
        for (int k = 0; k < 3; ++k) { EXPECT_LT(std::abs(prv(k)), limit); }
    }
}

//! Computed platform rate matches the finite-difference truth over a moving attitude.
TEST(StarTrackerTest, AngularVelocity) {
    StarTracker st;
    st.setDcmCB(prvToDcm(Eigen::Vector3d(10.0 * D2R, 0.0, 0.0)));

    auto const seq = sigmaBnFromAngles({0.0, 169.0, 169.9, 170.1, 171.2}, Eigen::Vector3d(1.0, 0.0, 0.0));
    auto const samples = drive(st, seq);
    auto const truthDeg = omegaTruthDeg(samples);

    for (size_t i = 0; i < samples.size(); ++i) {
        Eigen::Vector3d const moduleDeg = samples[i].omega_CN_C * R2D;
        for (int k = 0; k < 3; ++k) { EXPECT_NEAR(moduleDeg(k), truthDeg[i](k), 1e-6); }
    }
}

//! A second reset restores the initial state, so a repeated run gives the same output.
TEST(StarTrackerTest, ResetRestoresInitialState) {
    StarTracker st;
    st.setDcmCB(prvToDcm(Eigen::Vector3d(10.0 * D2R, 0.0, 0.0)));
    st.setPMatrix(Eigen::Matrix3d::Identity() * 1e-3);
    st.setWalkBounds(Eigen::Vector3d::Constant(1e-2));

    auto const seq = sigmaBnFromAngles({0.0, 1.0, 2.0, 3.0, 4.0}, Eigen::Vector3d(1.0, 0.0, 0.0));
    auto const first = drive(st, seq);
    auto const second = drive(st, seq);

    ASSERT_EQ(first.size(), second.size());
    for (size_t i = 0; i < first.size(); ++i) {
        EXPECT_EQ(first[i].beta_CN, second[i].beta_CN) << "sample " << i;
        EXPECT_EQ(first[i].omega_CN_C, second[i].omega_CN_C) << "sample " << i;
    }
}
