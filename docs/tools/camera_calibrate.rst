.. _camera_calibrate:

camera_calibrate
----------------

Overview
~~~~~~~~

The ``camera_calibrate`` tool can generate camera models suitable for use by
``camera_solve`` (:numref:`camera_solve`), and other ASP tools. This program
only solves for intrinsic camera parameters. To obtain the camera pose, use
``camera_solve``.

This tool is a wrapper around the `OpenCV camera calibration
<https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html>`_ software,
which takes care of converting the output into readily usable formats.

Other tools
~~~~~~~~~~~

ASP also ships the ``rig_calibrator`` program (:numref:`rig_calibrator`),
which calibrates the intrinsic and extrinsics of a rig of cameras, without
using a calibration target.

The ``bundle_adjust`` program can refine the intrinsics and extrinsics of
cameras, and can also constrain against a known well-aligned terrain (:numref:`floatingintrinsics`).

Example
~~~~~~~

::

    camera_calibrate --box-size-cm 4.28625 outputFolder \
      12 12 "images/image*.jpg"

Here, the checkerboard pattern has 13 squares in each direction, so 
12 inner corners. 

How to use
~~~~~~~~~~

::

     camera_calibrate [options] <output folder> \
        <num inner vertical corners>            \
        <num inner horizontal corners>          \
        <image wildcard>

The tool writes three camera model files in the output folder:
``solve_cam_params.txt``, ``vw_cam_params.tsai``, and ``ocv_cam_params.yml``.
The first is a camera calibration file for ``camera_solve``. The second is in
the ASP pinhole format. Its extrinsics are not solved for, so ASP can do
little with it. The last file is the OpenCV calibration output.

When passing the first file to ``camera_solve``, replace the wildcard image
path in it with the path to the images to solve for (not the checkerboard
images).

The inputs are multiple images of the same checkerboard pattern acquired with
the camera to calibrate. Specify the number of *inner* square corners in the
checkerboard pattern (width and height can be swapped) so that OpenCV knows
what to look for.

Also specify an image wildcard path such as ``"checkers/image*.jpg"``. It must
be in quotes so that the wildcard is not expanded before it is passed to the
tool. Without the ``--box-size`` parameter, the output calibration numbers are
unitless.

Command-line options
~~~~~~~~~~~~~~~~~~~~

-h, --help
    Display this help message.

--overwrite
    Recompute any intermediate steps already completed on disk.

--suppress-output
    Reduce the amount of program console output.

--box-size-cm <float>
    The size of the checkerboard squares in centimeters.

--duplicate-files
    Make a copy of the VisionWorkbench parameter file for each input camera.
