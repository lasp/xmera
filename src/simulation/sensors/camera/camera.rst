Executive Summary
-----------------
The camera module holds the model of a visual camera: its placement on the spacecraft, its lens and its sensor.
It publishes this model every time step so that image generators and flight software algorithms share a single
description of the camera. When an image generator is attached, the camera also requests images from it at the image
cadence and publishes them.

Module Assumptions and Limitations
----------------------------------
The module does not render or corrupt images itself. Sensor effects such as read noise, shot noise, dark current, and
pixel defects are described by the model parameters and are applied by the image generator that renders the scene.

Message Connection Descriptions
-------------------------------
The following table lists all the module input and output messages.  The module msg connection is set by the
user from python.  The msg type contains a link to the message structure definition, while the description
provides information on what this message is used for.

.. list-table:: Module I/O Messages
    :widths: 25 25 50
    :header-rows: 1

    * - Msg Variable Name
      - Msg Type
      - Description
    * - cameraModelOutMsg
      - :ref:`CameraModelMsgPayload`
      - camera parameters output message
    * - imageOutMsg
      - :ref:`CameraImageMsgPayload`
      - image rendered by the image generator
    * - centerOfBrightnessOutMsg
      - :ref:`OpNavCOBMsgPayload`
      - true center of brightness of the rendered image, if the generator provides it
    * - imageDiagnosticsOutMsg
      - :ref:`ImageDiagnosticsPayload`
      - diagnostics of the rendered image

Detailed Module Description
---------------------------
Every parameter is set through a setter and read back through the matching getter. The setters reject, with a logged
error, values that the camera model message cannot hold:

- ``setGaussianPointSpreadFunction`` requires an odd kernel size.
- ``setHorizontalVignetting``, ``setVerticalVignetting`` and ``setDistortion`` accept at most ``MAX_POLY_COEFF``
  coefficients.
- ``setImageFormat`` and ``setParentName`` require strings shorter than the message's character arrays.

The field of view is given edge-to-edge along the camera x and y axes, and the resolution as width and height in
pixels.

Image Generators
~~~~~~~~~~~~~~~~
An image generator implements the ``ImageGenerator`` interface (``imageGenerator.h``) and is attached with
``setImageGenerator``. At every time step the camera calls ``update`` with its model, so the generator can keep its
scene current. When the camera is on and the simulation time is a multiple of the image cadence, the camera then calls
``requestImage`` and writes the three image output messages. The image bytes stay valid until the next image.
Without a generator, the camera only publishes its model.

``setImageSaveDirectory`` saves every image the camera publishes to ``<directory>/<time in seconds>.png``, or
``.raw`` when the image format is ``RAW``. The directory must exist. An empty directory, the default, turns saving off.

``CielimImageGenerator`` renders images with Cielim over ZMQ. It reads the spacecraft state, epoch, rendering settings,
image diagnostics area of interest, and the celestial bodies added with ``addCelestialBody``. Its ``ClosedLoopMode``
selects when the scene is sent: ``ALL_FRAMES`` at every time step, ``REQUESTED_FRAMES`` only when an image is due, and
``OPEN_LOOP`` never (images are then never requested). ``setSaveFile`` records the protobuf stream to a file.

To support another renderer, implement ``ImageGenerator`` in a new SWIG module that imports
``simulation/sensors/camera/imageGenerator.i``, as ``cielim/cielimImageGenerator.i`` does.

User Guide
----------
.. code-block:: python
    :linenos:

    from xmera.simulation import camera, cielimImageGenerator

    cam = camera.Camera()
    cam.modelTag = "camera"
    cam.setCameraOn()
    cam.setParentName("spacecraft")
    cam.setCameraId(1)
    cam.setBodyToCameraMrp([0, 0, 1])
    cam.setCameraBodyFramePosition([0.1, 0, 0])
    cam.setResolution([1024, 1024])
    cam.setFieldOfView([0.3, 0.3])
    cam.setImageCadence(macros.sec2nano(10))
    cam.setFocalLength(0.05)
    cam.setReadNoise(5)
    cam.setShotNoise(True)

    generator = cielimImageGenerator.CielimImageGenerator()
    generator.setOpNavMode(cielimImageGenerator.ClosedLoopMode_ALL_FRAMES)
    generator.spacecraftInMsg.subscribeTo(scObject.scStateOutMsg)
    cam.setImageGenerator(generator)

    fswModule.cameraConfigInMsg.subscribeTo(cam.cameraModelOutMsg)
    imageProcessing.imageInMsg.subscribeTo(cam.imageOutMsg)
