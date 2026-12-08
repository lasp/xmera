// SPDX-License-Identifier: ISC
// Copyright (c) 2026, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

#include <architecture/messaging/messaging.h>

#include <gtest/gtest.h>
#include <simulation/sensors/camera/camera.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

namespace {
    constexpr uint64_t oneSecond = 1'000'000'000ULL;

    //! A fresh, empty directory for one test.
    std::filesystem::path makeSaveDirectory(std::string const &name) {
        std::filesystem::path const directory = std::filesystem::temp_directory_path() / ("cameraTest_" + name);
        std::filesystem::remove_all(directory);
        std::filesystem::create_directories(directory);
        return directory;
    }

    std::vector<uint8_t> readFile(std::filesystem::path const &path) {
        std::ifstream file(path, std::ios::binary);
        return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    }

    //! Records the calls a camera makes and returns a fixed image.
    class FakeImageGenerator : public ImageGenerator {
    public:
        void reset(uint64_t currentSimNanos) override {
            this->calls.push_back("reset");
        }

        void update(CameraModelMsgPayload const &camera, uint64_t currentSimNanos, bool imageDue) override {
            this->calls.push_back(imageDue ? "update(due)" : "update");
            this->lastCameraId = camera.cameraId;
        }

        std::optional<RenderedImage>
        requestImage(CameraModelMsgPayload const &camera, uint64_t currentSimNanos) override {
            this->calls.push_back("requestImage");
            if (!this->returnImage) { return std::nullopt; }
            RenderedImage image;
            image.buffer = this->imageBytes;
            image.imageType = 3;
            image.centerOfBrightness = this->centerOfBrightness;
            image.diagnostics.coverage = 0.25;
            return image;
        }

        std::vector<std::string> calls{};
        int lastCameraId{-1};
        bool returnImage{true};
        std::vector<uint8_t> imageBytes{1, 2, 3, 4};
        std::optional<Eigen::Vector2d> centerOfBrightness{Eigen::Vector2d{10.5, 20.5}};
    };

    //! A camera with a fake generator and readers on its image outputs.
    class CameraHarness {
    public:
        CameraHarness() {
            this->camera.setImageGenerator(this->generator);
            this->camera.setCameraId(7);
            this->camera.setImageCadence(2 * oneSecond);
            this->camera.setCameraOn();
            this->imageOut = this->camera.imageOutMsg.addSubscriber();
            this->centerOfBrightnessOut = this->camera.centerOfBrightnessOutMsg.addSubscriber();
            this->diagnosticsOut = this->camera.imageDiagnosticsOutMsg.addSubscriber();
        }

        std::shared_ptr<FakeImageGenerator> generator = std::make_shared<FakeImageGenerator>();
        Camera camera;
        ReadFunctor<CameraImageMsgPayload> imageOut;
        ReadFunctor<OpNavCOBMsgPayload> centerOfBrightnessOut;
        ReadFunctor<ImageDiagnosticsPayload> diagnosticsOut;
    };
}  // namespace

TEST(CameraImageGeneration, resetForwardsToGenerator) {
    CameraHarness harness;
    harness.camera.reset(0);
    EXPECT_EQ(harness.generator->calls, std::vector<std::string>{"reset"});
}

TEST(CameraImageGeneration, requestsImageOnlyAtCadence) {
    CameraHarness harness;
    harness.camera.updateState(oneSecond);
    harness.camera.updateState(2 * oneSecond);
    EXPECT_EQ(harness.generator->calls, (std::vector<std::string>{"update", "update(due)", "requestImage"}));
    EXPECT_EQ(harness.generator->lastCameraId, 7);
}

TEST(CameraImageGeneration, cameraOffNeverRequestsImage) {
    CameraHarness harness;
    harness.camera.setCameraOff();
    harness.camera.updateState(2 * oneSecond);
    EXPECT_EQ(harness.generator->calls, std::vector<std::string>{"update"});
    EXPECT_FALSE(harness.imageOut.isWritten());
}

TEST(CameraImageGeneration, zeroCadenceNeverRequestsImage) {
    CameraHarness harness;
    harness.camera.setImageCadence(0);
    harness.camera.updateState(2 * oneSecond);
    EXPECT_EQ(harness.generator->calls, std::vector<std::string>{"update"});
}

TEST(CameraImageGeneration, writesImageOutputs) {
    CameraHarness harness;
    harness.camera.updateState(2 * oneSecond);

    CameraImageMsgPayload const image = harness.imageOut();
    EXPECT_EQ(image.valid, 1);
    EXPECT_EQ(image.timeTag, 2 * oneSecond);
    EXPECT_EQ(image.cameraID, 7);
    EXPECT_EQ(image.imageType, 3);
    ASSERT_EQ(image.imageBufferLength, 4);
    auto const* bytes = static_cast<uint8_t const*>(image.imagePointer);
    EXPECT_EQ(std::vector<uint8_t>(bytes, bytes + 4), (std::vector<uint8_t>{1, 2, 3, 4}));

    OpNavCOBMsgPayload const centerOfBrightness = harness.centerOfBrightnessOut();
    EXPECT_TRUE(centerOfBrightness.valid);
    EXPECT_EQ(centerOfBrightness.cameraID, 7);
    EXPECT_DOUBLE_EQ(centerOfBrightness.centerOfBrightness[0], 10.5);
    EXPECT_DOUBLE_EQ(centerOfBrightness.centerOfBrightness[1], 20.5);

    EXPECT_DOUBLE_EQ(harness.diagnosticsOut().coverage, 0.25);
}

TEST(CameraImageGeneration, imageWithoutCenterOfBrightnessIsInvalidCenter) {
    CameraHarness harness;
    harness.generator->centerOfBrightness.reset();
    harness.camera.updateState(2 * oneSecond);
    EXPECT_FALSE(harness.centerOfBrightnessOut().valid);
}

TEST(CameraImageGeneration, emptyImageIsInvalid) {
    CameraHarness harness;
    harness.generator->imageBytes.clear();
    harness.camera.updateState(2 * oneSecond);
    EXPECT_EQ(harness.imageOut().valid, 0);
}

TEST(CameraImageGeneration, noImageLeavesOutputsUnwritten) {
    CameraHarness harness;
    harness.generator->returnImage = false;
    harness.camera.updateState(2 * oneSecond);
    EXPECT_FALSE(harness.imageOut.isWritten());
    EXPECT_FALSE(harness.centerOfBrightnessOut.isWritten());
    EXPECT_FALSE(harness.diagnosticsOut.isWritten());
}

TEST(CameraImageGeneration, imageStaysValidUntilNextImage) {
    CameraHarness harness;
    harness.camera.updateState(2 * oneSecond);
    void const* first = harness.imageOut().imagePointer;
    harness.camera.updateState(3 * oneSecond);
    EXPECT_EQ(harness.imageOut().imagePointer, first);
    auto const* bytes = static_cast<uint8_t const*>(first);
    EXPECT_EQ(bytes[3], 4);
}

TEST(CameraImageGeneration, withoutGeneratorOnlyPublishesModel) {
    Camera camera;
    camera.setCameraOn();
    camera.setImageCadence(oneSecond);
    auto modelOut = camera.cameraModelOutMsg.addSubscriber();
    auto imageOut = camera.imageOutMsg.addSubscriber();
    camera.updateState(oneSecond);
    EXPECT_TRUE(modelOut.isWritten());
    EXPECT_FALSE(imageOut.isWritten());
}

TEST(CameraImageGeneration, savesImageBytesAsPng) {
    CameraHarness harness;
    std::filesystem::path const directory = makeSaveDirectory("png");
    harness.camera.setImageSaveDirectory(directory.string());
    harness.camera.updateState(2 * oneSecond);
    EXPECT_EQ(readFile(directory / "2.000000.png"), (std::vector<uint8_t>{1, 2, 3, 4}));
    std::filesystem::remove_all(directory);
}

TEST(CameraImageGeneration, savesRawImageWithRawExtension) {
    CameraHarness harness;
    std::filesystem::path const directory = makeSaveDirectory("raw");
    harness.camera.setImageFormat("RAW");
    harness.camera.setImageSaveDirectory(directory.string());
    harness.camera.updateState(2 * oneSecond);
    EXPECT_TRUE(std::filesystem::exists(directory / "2.000000.raw"));
    std::filesystem::remove_all(directory);
}

TEST(CameraImageGeneration, savesNothingWithoutDirectory) {
    CameraHarness harness;
    std::filesystem::path const directory = makeSaveDirectory("none");
    harness.camera.updateState(2 * oneSecond);
    EXPECT_TRUE(std::filesystem::is_empty(directory));
    std::filesystem::remove_all(directory);
}
