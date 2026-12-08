Executive Summary
-----------------
The camera module holds the model of a visual camera: its placement on the spacecraft, its lens and its sensor.
It publishes this model every time step so that image generators and flight software algorithms share a single
description of the camera.

Module Assumptions and Limitations
----------------------------------
The module does not render or corrupt images. Sensor effects such as read noise, shot noise, dark current, and pixel
defects are described by the model parameters and are applied by the image generator that renders the scene.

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

User Guide
----------
.. code-block:: python
    :linenos:

    from xmera.simulation import camera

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

    fswModule.cameraConfigInMsg.subscribeTo(cam.cameraModelOutMsg)
