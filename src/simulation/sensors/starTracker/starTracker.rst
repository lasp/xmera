Executive Summary
-----------------

Sensor model to simulate a Star Tracker.

The module
:download:`PDF Description </../../src/simulation/sensors/starTracker/_Documentation/Xmera-star_tracker-20161101.pdf>`
contains further information on this module's function,
how to run it, as well as testing.
The corruption types are outlined in this
:download:`PDF Description </../../src/simulation/sensors/imuSensor/_Documentation/XmeraCorruptions.pdf>`.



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
    * - scStateInMsg
      - :ref:`SCStatesMsgPayload`
      - sc input state message
    * - sensorOutMsg
      - :ref:`STSensorMsgPayload`
      - sensor output state message


Module Settings
---------------
Set these attributes from Python before the simulation starts.

.. list-table:: Module Settings
    :widths: 25 25 50
    :header-rows: 1

    * - Attribute
      - Type
      - Description
    * - dcm_CB
      - 3x3 matrix
      - Direction cosine matrix from the body frame B to the case frame C. The default is the identity matrix.
    * - PMatrix
      - 3x3 matrix
      - Matrix square root of the attitude error covariance. Do not use the covariance. The default is zero, which
        gives no noise.
    * - walkBounds
      - 3 vector
      - [rad] Limit of the random walk for each error component. The module uses each limit as a 3-sigma limit.
        A value of zero or less removes the limit. The default is zero.

For example::

    tracker = starTracker.StarTracker()
    tracker.dcm_CB = dcm_CB
    tracker.PMatrix = np.diag([sigma, sigma, sigma])
    tracker.walkBounds = [bound, bound, bound]

The reset method makes a new error model from ``RNGSeed`` and sets the previous output to zero. Thus, each run after a
reset starts with the same noise sequence.
