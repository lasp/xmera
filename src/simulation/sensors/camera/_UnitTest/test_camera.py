# SPDX-License-Identifier: ISC
# Copyright (c) 2015, Autonomous Vehicle System Lab, University of Colorado at Boulder
# Copyright (c) 2024, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder
#

import numpy as np

from xmera.architecture import messaging
from xmera.simulation import camera
from xmera.utilities import SimulationBaseClass
from xmera.utilities import macros


def test_camera():
    """
    **Validation Test Description**

    Every camera parameter set through its setter is published unchanged on ``cameraModelOutMsg``.
    """
    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"
    unitTestSim = SimulationBaseClass.SimBaseClass()
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, macros.sec2nano(0.5)))

    module = camera.Camera()
    module.modelTag = "cameras"
    unitTestSim.AddModelToTask(unitTaskName, module)

    module.setCameraOn()
    module.setBodyToCameraMrp([0, 0, 1])
    module.setCameraBodyFramePosition([1, 1, 1])
    module.setParentName("name")
    module.setCameraId(1)
    module.setResolution([2,2])
    module.setFieldOfView([2.2, 2.2])
    module.setImageCadence(1)
    module.setFocalLength(2.1)
    module.setGaussianPointSpreadFunction(3)
    module.setReadNoise(2.3)
    module.setShotNoise(True)
    module.setDarkCurrent(0.4)
    module.setSystemGain(3.3)
    module.setExposureTime(1.1)
    module.setGammaCorrection(1.1)
    module.setApertureRadius(0.1)
    module.setSensorWidth(0.5)
    module.setSensorHeight(0.6)
    module.setFullWellCapacity(1000.5)
    module.setIntegrationWeightFactor(1.1)
    module.setRedQuantumEfficiency([0.8, 0.7, 0.6])
    module.setGreenQuantumEfficiency([0.5, 0.6, 0.7])
    module.setBlueQuantumEfficiency([0.6, 0.7, 0.6])
    module.setHorizontalVignetting([0.1, 0.2, 0.3, 0.4])
    module.setVerticalVignetting([0.5, 0.6, 0.7, 0.8])
    module.setDistortion([0.2, 0.4, 0.6, 0.8])
    module.setTransmission(0.9)
    module.setImageFormat("png")
    module.setBitDepth(8)
    module.setDarkCurrentPattern(42)
    module.setDarkCurrentStdDeviation(0.02)
    module.setIsGrayscale(True)
    module.setPixelDefectPattern(7)
    module.setStuckPixelRate(0.01)
    module.setDeadPixelRate(0.03)

    # Setup logging on the test module output message so that we get all the writes to it
    dataLogCameraModel = module.cameraModelOutMsg.recorder()
    fswCameraReader = messaging.CameraModelMsgReader()
    fswCameraReader.subscribeTo(module.cameraModelOutMsg)
    unitTestSim.AddModelToTask(unitTaskName, dataLogCameraModel)

    # Need to call the self-init and cross-init methods
    unitTestSim.InitializeSimulation()

    # Set the simulation time.
    # NOTE: the total simulation time may be longer than this value. The
    # simulation is stopped at the next logging event on or after the
    # simulation end time.
    unitTestSim.ConfigureStopTime(macros.sec2nano(0.5))  # seconds to stop simulation

    # Begin the simulation time run set above
    unitTestSim.ExecuteSimulation()

    fswCamera = fswCameraReader()
    np.testing.assert_equal(fswCamera.cameraId, module.getCameraId(), "Test failed reader camera ID")
    np.testing.assert_array_equal(fswCamera.fieldOfView, np.array(module.getFieldOfView()).reshape(2),
                                  "Test failed reader field of view")

    np.testing.assert_array_equal(dataLogCameraModel.cameraBodyFramePosition[-1, :],
                                  np.array(module.getCameraBodyFramePosition()).reshape(3),
                                  "Test failed camera position in the body frame")
    np.testing.assert_array_equal(dataLogCameraModel.bodyToCameraMrp[-1, :],
                                  np.array(module.getBodyToCameraMrp()).reshape(3),
                                  "Test failed MRP defining the orientation of the camera frame relative to the body frame")
    np.testing.assert_array_equal(dataLogCameraModel.resolution[-1, :], np.array(module.getResolution()).reshape(2),
                                  "Test failed camera resolution")
    np.testing.assert_array_equal(dataLogCameraModel.fieldOfView[-1, :], np.array(module.getFieldOfView()).reshape(2),
                                  "Test failed camera field of view")
    np.testing.assert_equal(dataLogCameraModel.cameraId, module.getCameraId(), "Test failed camera ID")
    np.testing.assert_equal(dataLogCameraModel.isOn, module.isCameraOn(), "Test failed isOn")
    np.testing.assert_equal(dataLogCameraModel.parentName, module.getParentName(),
                            "Test failed name of the parent body to which the camera should be attached")
    np.testing.assert_equal(dataLogCameraModel.renderRate, module.getImageCadence(),
                            "Test failed frame time interval at which to capture images")
    np.testing.assert_equal(dataLogCameraModel.focalLength, module.getFocalLength(),
                            "Test failed camera focal length")
    np.testing.assert_equal(dataLogCameraModel.gaussianPointSpreadFunction, module.getGaussianPointSpreadFunction(),
                            "Test failed size of square Gaussian kernel to model point spread function")
    np.testing.assert_equal(dataLogCameraModel.readNoise, module.getReadNoise(),
                            "Test failed read noise standard deviation")
    np.testing.assert_equal(dataLogCameraModel.shotNoise, module.getShotNoise(),
                            "Test failed shot noise")
    np.testing.assert_equal(dataLogCameraModel.darkCurrent, module.getDarkCurrent(),
                            "Test failed dark current")
    np.testing.assert_equal(dataLogCameraModel.systemGain, module.getSystemGain(),
                            "System failed mapping from current to pixel intensity")
    np.testing.assert_equal(dataLogCameraModel.exposureTime, module.getExposureTime(),
                            "System failed exposure time")
    np.testing.assert_equal(dataLogCameraModel.gammaCorrection, module.getGammaCorrection(),
                            "System failed gamma correction")
    np.testing.assert_equal(dataLogCameraModel.apertureRadius, module.getApertureRadius(),
                            "Test failed aperture radius")
    np.testing.assert_equal(dataLogCameraModel.sensorWidth, module.getSensorWidth(),
                            "Test failed sensor width")
    np.testing.assert_equal(dataLogCameraModel.sensorHeight, module.getSensorHeight(),
                            "Test failed sensor height")
    np.testing.assert_equal(dataLogCameraModel.fullWellCapacity, module.getFullWellCapacity(),
                            "Test failed full well capacity")
    np.testing.assert_equal(dataLogCameraModel.integrationWeightFactor, module.getIntegrationWeightFactor(),
                            "Test failed integration weight factor")
    np.testing.assert_array_equal(dataLogCameraModel.redQuantumEfficiency[-1, :],
                                  np.array(module.getRedQuantumEfficiency()).reshape(3),
                                  "Test failed red QE curve")
    np.testing.assert_array_equal(dataLogCameraModel.greenQuantumEfficiency[-1, :],
                                  np.array(module.getGreenQuantumEfficiency()).reshape(3),
                                  "Test failed green QE curve")
    np.testing.assert_array_equal(dataLogCameraModel.blueQuantumEfficiency[-1, :],
                                  np.array(module.getBlueQuantumEfficiency()).reshape(3),
                                  "Test failed blue QE curve")
    np.testing.assert_array_equal(np.array(dataLogCameraModel.horizontalVignetting[-1, :len(module.getHorizontalVignetting())]),
                                  np.array(module.getHorizontalVignetting()).reshape(-1),
                                  "Test failed horizontal Vignetting coefficients")
    np.testing.assert_array_equal(np.array(dataLogCameraModel.verticalVignetting[-1, :len(module.getVerticalVignetting())]),
                                  np.array(module.getVerticalVignetting()).reshape(-1),
                                  "Test failed vertical Vignetting coefficients")
    np.testing.assert_array_equal(np.array(dataLogCameraModel.distortion[-1, :len(module.getDistortion())]),
                                  np.array(module.getDistortion()).reshape(-1),
                                  "Test failed distortion coefficients")
    np.testing.assert_equal(dataLogCameraModel.transmission, module.getTransmission(),
                            "Test failed transmission rate of lens")
    np.testing.assert_equal(dataLogCameraModel.imageFormat, module.getImageFormat(),
                            "Test failed image format")
    np.testing.assert_equal(dataLogCameraModel.bitDepth, module.getBitDepth(),
                            "Test failed bit depth")
    np.testing.assert_equal(dataLogCameraModel.darkCurrentPattern, module.getDarkCurrentPattern(),
                            "Test failed dark current pattern seed")
    np.testing.assert_equal(dataLogCameraModel.darkCurrentStdDeviation, module.getDarkCurrentStdDeviation(),
                            "Test failed dark current standard deviation")
    np.testing.assert_equal(dataLogCameraModel.isGrayscale, module.getIsGrayscale(),
                            "Test failed grayscale flag")
    np.testing.assert_equal(dataLogCameraModel.pixelDefectPattern, module.getPixelDefectPattern(),
                            "Test failed pixel defect pattern seed")
    np.testing.assert_equal(dataLogCameraModel.stuckPixelRate, module.getStuckPixelRate(),
                            "Test failed stuck pixel rate")
    np.testing.assert_equal(dataLogCameraModel.deadPixelRate, module.getDeadPixelRate(),
                            "Test failed dead pixel rate")


def test_camera_setter_validation():
    """Setters keep the previous value when given one the camera model message cannot hold."""
    module = camera.Camera()
    module.setGaussianPointSpreadFunction(3)
    module.setGaussianPointSpreadFunction(4)
    assert module.getGaussianPointSpreadFunction() == 3

    coefficients = [0.1, 0.2]
    tooMany = [0.1] * 11
    for setter, getter in [(module.setDistortion, module.getDistortion),
                           (module.setHorizontalVignetting, module.getHorizontalVignetting),
                           (module.setVerticalVignetting, module.getVerticalVignetting)]:
        setter(coefficients)
        setter(tooMany)
        np.testing.assert_array_equal(np.array(getter()).reshape(-1), coefficients)

    module.setImageFormat("png")
    module.setImageFormat("a" * 12)
    assert module.getImageFormat() == "png"

    module.setParentName("sc")
    module.setParentName("a" * 256)
    assert module.getParentName() == "sc"


if __name__ == "__main__":
    test_camera()
    test_camera_setter_validation()
