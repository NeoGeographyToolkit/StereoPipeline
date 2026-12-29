.. _cam_gen:

cam_gen
-------

This program can create Pinhole (:numref:`pinholemodels`), Optical Bar
(:numref:`panoramic`), and CSM (:numref:`csm`) camera models, given camera's
optical center, focal length, pixel pitch, the longitude-latitude coordinates of
the camera image corners (or some other pixels) as measured on a DEM.

This tool can also approximate any camera supported by ASP, and produce a camera
given geodetic coordinates of the camera center and roll, pitch, and yaw angles.

A datum (and a height above it) can be used instead of the DEM. Normally all
these inputs are known only approximately, so the output camera model will not
be quite precise either, yet it could be good enough to refine later with bundle
adjustment, which can also make use of the GCP file that this tool creates.

This program can be used with historical images (:numref:`kh4`) for which camera
position and orientation is not known. If the corners of the image on the ground
are not known, they could be guessed in Google Earth. :numref:`skysat` makes use
of ``cam_gen`` for SkySat images. It can also help avoid full Structure-from-Motion (:numref:`sfm`).

The accuracy of this tool decreases as the field of view becomes very narrow. In
that case it is suggested to use it to approximate a good known camera rather
than creating a camera from scratch given corner ground coordinates
(:numref:`cam_gen_prior`). The ``sat_sim`` program (:numref:`sat_sim`) can also
create cameras, taking into account the orbit and look angle of the camera.

See :numref:`cam_gen_validation` for how to validate the created cameras, and 
:numref:`initial_terrain` for how to find a reference DEM.

Usage::

      cam_gen [options] <image-file> -o <camera-file>

Examples
~~~~~~~~

.. _cam_gen_pinhole:

Pinhole cameras
^^^^^^^^^^^^^^^

To create a Pinhole (:numref:`pinholemodels`) camera, given the longitude and
and latitude of the image corners and camera intrinsics, run::

     cam_gen                             \
       --refine-camera                   \
       --lon-lat-values                  \
       '-122.389 37.627 -122.354 37.626 
        -122.358 37.612 -122.393 37.613' \
       --reference-dem dem.tif           \
       --focal-length 553846.153846      \
       --optical-center 1280 540         \
       --pixel-pitch 1                   \
       img.tif                           \
       -o img.tsai                       \
       --gcp-file img.gcp                \
       --gcp-std 1e-2

The image corners corresponding to the lon-lat values are traversed
in the order (0, 0) (w, 0) (w, h), (0, h) where w and h are the
image width and height.

Some other pixels can be used instead of image corners, with the
``--pixel-values`` option. 

Here we assume that the pixel pitch is 1, hence both the focal length and the
optical center are in units of pixels. If the focal length and pixel pitch are
given in meters, and one assumes the optical center to be the center of the
image, then the optical center passed to this tool should be about half of the
image width and height, with both multiplied by the pixel pitch, to make them in
meters as well.

This procedure is not as accurate as approximating an existing camera
(:numref:`cam_gen_prior`).
  
The camera center, if known, can be set with the option ``--camera-center`` or
``--camera-center-llh``. Otherwise the program will solve for it.

Lens distortion parameters, if needed, can be added manually to the produced
files (:numref:`pinholemodels`).

To create the camera in the CSM Frame format (:numref:`csm`), ensure the output
camera has the ``.json`` extension instead of ``.tsai``.

See :numref:`cam_gen_validation` for how to validate the created cameras.

.. _cam_gen_opticalbar:

Optical bar cameras
^^^^^^^^^^^^^^^^^^^

For creating optical bar cameras, the camera parameters must be passed in using
the ``--sample-file`` option instead of specifying them all manually. Setting the
focal length, pixel pitch, or distortion on the command line for an optical bar
camera results in an error, as these are read from the sample file. An example
is in :numref:`kh9`.

The sample file is a template for all images taken with the same camera. The
focal length and pixel pitch are properties of the camera, and are read from the
sample file. The optical center depends on how each image was scanned and
cropped, so the one in the sample file (``image_center``) is not used. It is set
to the image center, or to the value of ``--optical-center``, in the units of the
pixel pitch. For example, for a pixel pitch of 0.112 and an optical center at
pixel (16000, 680), use ``--optical-center 1792 76.16``. The two values must not
be in quotes. The optical center that is used is printed, in pixels.

As of build 2026/12 (:numref:`release`), the option ``--optical-bar-preset``
writes the design motion of a known system after the pose is fit. The values
are ``kh9``, ``kh4b``, and ``kh4a``, and ``--optical-bar-camera``
(``forward`` or ``aft``) must be set as well. The preset sets the focal length,
in the units of the sample file, and the motion compensation factor, negative
for the forward camera and positive for the aft one. The velocity has the
length of the displacement over the scan, :math:`P c h / \cos^2(t)`, where
:math:`P` is the imaged pan angle (image width times pixel pitch over the
focal length), :math:`h` is the camera height above the datum, and :math:`c`
and :math:`t` are 0.0154 and 10 degrees for KH-9, and 0.01321 and 15.23
degrees for KH-4B. It is zero for KH-4A, as the design value is not known. The
velocity points along the ground track, found from the direction of the scan
axis and the rotation of the Earth. The fitted camera center becomes the one at
mid-scan. With ``--refine-camera``, the camera is then refined again with this
motion. The sample file must have a velocity line (``velocity = 0 0 0`` is
fine).

For fitting a CSM linescan camera to an Optical Bar camera, see
:numref:`opticalbar2csm`.

.. _cam_gen_prior:

Fit a prior camera
^^^^^^^^^^^^^^^^^^

This tool can also create a Pinhole camera approximating any camera supported by
ASP, such as from ISIS cubes, RPC cameras, etc., as long as the intrinsics are
approximately known. For that, it will shoot rays from the image corners (and also
some inner points) using the provided camera that will intersect the provided
DEM, determining the footprint on the ground. This will be used to find the
best-fit pinhole model. 

In this case, the corner longitude-latitude coordinates need not be specified.

Here is an example for ISIS cameras::

     cam_gen image.cub --input-camera image.cub     \
       --focal-length 1000 --optical-center 500 300 \
       --pixel-pitch 1                              \
       --gcp-std 1 --refine-camera                  \
       --reference-dem dem.tif                      \
       --height-above-datum 4000                    \
       -o output.tsai --gcp-file output.gcp 

Here we passed the image as the input camera, since for ISIS cubes (and
also for some RPC cameras) the camera information is not stored in a
separate camera file.

If desired to refine the intrinsics, including the focal length and lens
distortion, one has to produce CSM cameras (:numref:`cam_gen_frame`).

If a DEM is not used on input, pass the correct datum for the planet.
For example: ``--datum D_MARS``. 

The ``--height-above-datum`` option will not be used if the input DEM covers the
image ground footprint.

See :numref:`cam_gen_validation` for how to validate the created cameras.

.. _cam_gen_frame:

CSM Frame cameras
^^^^^^^^^^^^^^^^^

This program can create a CSM Frame camera (:numref:`csm`) given the ground
coordinates of the image corners and the camera intrinsics. The approach is in
:numref:`cam_gen_pinhole`, except that the output camera has the ``.json``
extension.

In addition, ``cam_gen`` can create a CSM Frame camera that approximates any
given camera supported by ASP. In this mode, lens distortion is modeled as well.
When the input camera is of CSM type to start with, see :numref:`csm_refit_dist`.

If the input camera is Pinhole with radial-tangential (Tsai) distortion, or no
distortion at all (:numref:`pinholemodels`), it can be converted exactly to a CSM
Frame model (with latest ASP), as::

  cam_gen input.tif           \
    --input-camera input.tsai \
    -o output.json

See :numref:`cam_gen_validation` for how to validate the created cameras.

For any other camera or distortion type, the best-fit model is found. An
additional solver pass can be invoked, which can refine the intrinsics, that is,
the focal length, optical center, and the distortion coefficients. See the
``--distortion`` option in :numref:`cam_gen_options` for the distortion model.

Good initial guesses, especially for the focal length and optical center, are
still expected.

Example::

  cam_gen input.tif                             \
    --input-camera input.xml                    \
    --reference-dem dem.tif                     \
    --focal-length 30000                        \
    --optical-center 3000 2000                  \
    --pixel-pitch 1                             \
    --refine-camera                             \
    --refine-intrinsics focal_length,distortion \
    -o output.json

Here it was assumed that the pixel pitch was 1. The pixel pitch can also be in
millimeters, but then the focal length and optical center must be in the same
units. Upon conversion to CSM Frame cameras, the focal length is kept as-is, but
the optical center is divided by the pixel pitch, as CSM expects pixel units. 

It is suggested to not optimize the optical center (at least in a first pass),
as that correlates with the camera pose and can lead to an implausible solution.
The ``--distortion`` option need not be set, as the program will try to figure
that out.

If invoked with ``--refine-intrinsics none``, the provided intrinsics will be
passed to the CSM model, but then only the camera pose will be refined. This
is different than just using ``--refine-camera`` alone, which does not support
lens distortion.

If the camera model is contained within the image, pass the image to
``--input-camera``. Instead of specifying the focal length, optical center,
and distortion, one can pass a camera model having those to ``--sample-file``.

To transfer the intrinsics produced by the invocation above to another camera
acquired with the same sensor, run::

  cam_gen input2.tif            \
    --input-camera input2.xml   \
    --reference-dem dem.tif     \
    --pixel-pitch 1             \
    --refine-camera             \
    --refine-intrinsics none    \
    --sample-file output.json   \
    -o output2.json

The produced camera intrinsics can be jointly refined with other frame or
linescan cameras using ``bundle_adjust`` (:numref:`ba_frame_linescan`).

Several lens distortion models are supported (option ``--distortion-type``,
:numref:`cam_gen_options`).
 
See :numref:`cam_gen_validation` for how to validate the created cameras.

.. _csm_refit_dist:

CSM Frame cameras distortion refit
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

If the input is a frame camera, stored either as a CSM camera or as an ISIS cube,
this program can refit only its lens distortion to a different model type, keeping
the pose, focal length, and optical center exactly as in the input.

This is useful when it is desired to create a lens distortion model with more
degrees of freedom, which can later be optimized (:numref:`floatingintrinsics`).
This is used to recalibrate the across-track distortion in the TGO CaSSIS
workflow (:numref:`cassis`).

A reference surface is needed to relate pixels to ground points. Pass a
reference DEM with ``--reference-dem`` or, for a flat surface, a datum with
``--datum`` (such as ``D_MARS``). The DEM option will work on any body, while
the datum option is restricted to a few well-known types.

Example::

    cam_gen image.tif                \
      --input-camera camera.json     \
      --csm-refit-distortion         \
      --distortion-type transverse   \
      --refine-intrinsics distortion \
      --datum D_MARS                 \
      -o refit_camera.json

The input can also be an ISIS cube (see an example for the Viking Orbiter,
:numref:`viking`). This requires the 2026-07-27 build or later
(:numref:`release`).

See :numref:`cam_gen_validation` for how to validate the produced model.

.. _csm_refit_pose:

CSM Frame cameras pose refit
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Sometimes it is desired to replace the lens distortion of a CSM Frame camera with
a different one, for example a distortion field produced by a solver, which may
carry a systematic bias. To keep the camera imaging the same ground as the input,
its pose must be recomputed after the new distortion is transplanted in.

With ``--csm-refit-pose``, the input camera is copied, the new distortion is set
via ``--distortion`` (with ``--distortion-type``) and held fixed, and only the
pose is re-solved. The ground points are found by ray-casting the input camera
onto a reference surface (a DEM, via ``--reference-dem``, or a datum, via
``--datum``), so the output conforms to the input camera's footprint.

The orientation is free, so most of the effort goes into re-pointing the camera.
The camera center can be constrained with ``--camera-position-uncertainty``
(horizontal and vertical values, in meters), so it stays near the input position
rather than drifting in the projection-neutral gauge. This mode is mutually
exclusive with ``--csm-refit-distortion``.

Example::

    cam_gen image.tif                                           \
      --input-camera camera.json                                \
      --csm-refit-pose                                          \
      --distortion-type transverse                              \
      --distortion "0 1.2 0 0 0 0 0 0 0 0 0 0 1 0 0 0 0 0 0 0"  \
      --camera-position-uncertainty 100,100                     \
      --reference-dem dem.tif                                   \
      -o refit_camera.json

Here the transverse distortion (:numref:`csm_frame_def`) is left nominal except
for one non-trivial term. In practice the 20 coefficients would come from the
solver whose bias motivated the refit.

See :numref:`cam_gen_validation` for how to validate the produced model.

.. _cam_gen_linescan:

CSM linescan cameras
^^^^^^^^^^^^^^^^^^^^

This program can take as input a linescan camera, such as WorldView
(:numref:`dg_tutorial`), Pleiades (:numref:`pleiades`), ASTER (:numref:`aster`),
SPOT 1-7 (:numref:`spot14`, etc.), PeruSat (:numref:`perusat1`), and CSM
(:numref:`csm`), and convert it to the CSM linescan model state format
(:numref:`csm_state`). This allows one to use ASP with a combination of linescan
cameras from different vendors and also with Frame cameras
(:numref:`ba_frame_linescan`).

An example is as follows::

    cam_gen --camera-type linescan       \
      input.tif --input-camera input.xml \
      -o output.json

The option ``--bundle-adjust-prefix`` can be used to apply an adjustment to the
camera on loading.

For fitting a CSM linescan camera to an Optical Bar camera, see
:numref:`opticalbar2csm`.

The ``cam_test`` program (:numref:`cam_test`) can verify the agreement between
the input and output cameras. Do not specify the ``--bundle-adjust-prefix``
option for such experiments, as the original camera does not have the adjustment
applied to it, the produced one does, and ``cam_test`` will apply such an
adjustment to both.

If desired to create linescan cameras to given specifications, use instead
``sat_sim`` (:numref:`sat_sim`).

See :numref:`cam_gen_validation` for how to validate the created cameras.

.. _cam_gen_linescan_crop:

Cropping a linescan camera
^^^^^^^^^^^^^^^^^^^^^^^^^^

To crop a linescan camera to a range of image lines, run::

    cam_gen --camera-type linescan       \
      input.tif --input-camera input.xml \
      --linescan-crop 1000 2000          \
      --linescan-crop-margin 500         \
      -o output.json

This keeps 2000 lines, starting with line 1000 (counting from 0). The image must
be cropped the same way, such as with::

    gdal_translate -srcwin 0 1000 <width> 2000 input.tif output.tif

where ``<width>`` is the image width. Here, ``input.tif`` is the uncropped image.
The produced camera is in the CSM model state format (:numref:`csm_state`). Its
number of lines and the times of the image lines are updated.

The positions and orientations are not resampled. Only those needed to
interpolate the camera poses for the kept lines are kept, the rest are removed.
These are the four at or before the first image line, the four after the last
image line, and those in between, as the poses are found with Lagrange
interpolation of order 8. That makes the produced camera agree with the
original one for the kept lines, to within numerical precision.

This can be validated by mapprojecting (:numref:`mapproject`) the original
image with the original camera, and the cropped image with the cropped camera,
onto the same DEM and grid, and comparing the results (:numref:`geodiff`).

.. _cam_gen_linescan_intrinsics:

Shared intrinsics for linescan cameras
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Linescan cameras of the same sensor that were fit separately, such as ASTER
cameras (:numref:`aster`), can end up with different intrinsics (focal length,
detector origin, and lens distortion) whose differences are absorbed by the
orientations. For example, a shift of the detector origin by some pixels is
matched by a rotation about the flight direction. Such cameras then disagree in
orientation at the same time, even if they image the ground equally well. This
is an issue when they are tied together, as with a rig (:numref:`jitter_rig`).

As of build 2026/12 (:numref:`release`), the intrinsics of a reference camera of
the same sensor can be given to a linescan camera with::

    cam_gen --camera-type linescan              \
      input.tif --input-camera input.json       \
      --linescan-intrinsics-from reference.json \
      -o output.json

The intrinsics of ``reference.json`` replace those of the input camera. The rays
of the pixels of an image line, in the camera frame, are then compared before
and after, and the rotation that best maps the new rays onto the old ones is
applied to all orientations. The positions and times are kept. The produced
camera is in the CSM model state format (:numref:`csm_state`).

The largest change in the ray of a pixel is printed, in pixels. If the two
cameras are of the same sensor, this is well below a pixel (0.06 pixels for the
ASTER cameras of one pass), and the produced camera images the ground as before.
A warning is printed when it is over half a pixel.

This can be validated with ``cam_test`` (:numref:`cam_test`), comparing the input
and produced cameras.

An example of using this for ASTER cameras on a rig is in :numref:`aster_rig`.

.. _opticalbar2csm:

Fit CSM to Optical Bar
^^^^^^^^^^^^^^^^^^^^^^

Optical bar cameras (:numref:`panoramic`) can be approximated very well by CSM
(:numref:`csm`) linescan cameras. Example usage::

    cam_gen --camera-type linescan \
        input.tif                  \
        --input-camera input.tsai  \
        -o output.json

It is very important to note that the images acquired with this sensor, such as
for KH-9 (:numref:`kh9`), are usually stored on disk with the scan lines parallel
to image columns. The CSM linescan model assumes that the scan lines are parallel
to the image lines.

Because of this, the invocation above does an in-sensor 90-degree clockwise
rotation. The image must be rotated as well, to be consistent with the new camera. 

The preferred way to rotate an image is with the ``image_mosaic`` option
``--rotate-90`` (:numref:`image_mosaic`). This will handle large images, unlike
the ImageMagick ``convert`` program. 

The input and output cameras are not directly comparable via ``cam_test``
(:numref:`cam_test`) because of the in-sensor rotation, yet a sanity check of
the output camera against itself can take place. 

These images and camera models can be compared with the help of mapprojection
(:numref:`cam_gen_validation`). The original image and cameras are passed to one
mapprojection command, then the new image and new camera to another. The resulting
images should agree at the pixel level.

To crop the produced linescan camera, take the rotated image and the produced
camera, and follow :numref:`cam_gen_linescan_crop`.

.. _cam_gen_extrinsics:

Geodetic coordinates and angles
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Given a file named ``extrinsics.txt`` with lines of the form::

  # image, lon, lat, height_above_datum, roll, pitch, yaw
  img.tif, -95.092, 29.508, 1280.175, 0.073, 11.122, 144.002

the command::

  cam_gen                       \
    --extrinsics extrinsics.txt \
    --sample-file sample.tsai   \
    --datum WGS84

will write for each line a camera model based on these measurements of camera
position and orientation. The heights are in meters, measured above the
specified datum. The camera model file is obtained from the image name 
by replacing the extension with ``.tsai``.

The three angles are applied in the order roll, pitch, yaw, starting from the
camera pointing straight down, which is the camera z axis. The yas is measured
from the North direction (x axis).

The intrinsics are taken from the sample file, an example of which is in 
:numref:`file_format`. Only the focal length, optical center, lens distortion,
and pixel pitch values from such a file are used. 

The text file passed in to ``--extrinsics`` can have the entries in any order,
and additional entries as well, as long as there is one-to-one correspondence
between the names in the starting header line and the values in subsequent
lines. All the desired named columns must exist, with these precise names.
Comma and space can be used as separators. Empty lines and lines starting with
the pound sign are ignored.

Such functionality can be helpful for processing images acquired with an
aircraft that records metadata in a list (:numref:`sfmicebridge`), or in EXIF
(:numref:`sfm_uas`).

See :numref:`cam_gen_validation` for how to validate the created cameras.

.. _cam_gen_vendor:

Vendor exterior orientation
^^^^^^^^^^^^^^^^^^^^^^^^^^^

A commercial frame-camera delivery gives, per image, the camera position in a
projected coordinate system and the orientation as omega, phi, and kappa angles,
plus a separate interior-orientation (camera) file. These do not match the
roll, pitch, and yaw convention above, so ``cam_gen`` reads them with
``--vendor``. Only the ESRI convention is supported, in which the positions are
in a projected coordinate system and the angles are referenced to the projected
grid. Example::

    cam_gen --vendor esri           \
      --extrinsics   block_eop.txt  \
      --intrinsics   camera.csv     \
      --image-list   images.txt     \
      --output-dir   cameras        \
      --t_srs        EPSG:32617

One Pinhole ``.tsai`` camera per image is written to the output directory, and
the list of cameras (in the image-list order) is saved as
``cameras/camera_list.txt``, for use with ``bundle_adjust``. A worked end-to-end
example, including a reference terrain, camera validation, and bundle adjustment,
is in :numref:`aerial_bathymetry`.

.. _cam_gen_rpc:

Export RPC
^^^^^^^^^^

If the input image has an associated RPC camera model (:numref:`rpc`), whether
embedded in the image, or in a separate file with an .RPB or _RPC.TXT suffix,
the ``cam_gen`` program can export it to a separate XML file, as follows::

    cam_gen             \
      --camera-type rpc \
      input.tif         \
      -o output.xml

An input camera in XML format can be explicitly specified via
``--input-camera``, if not embedded in the image. Example::

    cam_gen                     \
      --camera-type rpc         \
      input.tif                 \
      --input-camera camera.xml \
      -o output.xml

See the `GeoTiff RPC documentation
<https://gdal.org/en/stable/drivers/raster/gtiff.html#georeferencing>`_ for how
the RPC model associated with an image is specified, and regarding the *order of
lookup* if several candidates exist.

To create an RPC camera model from another camera type, or to refit an existing
one, use ``cam2rpc`` (:numref:`cam2rpc`).

Further refinement
~~~~~~~~~~~~~~~~~~

The camera obtained using this tool (whether with or without the
``--refine-camera`` option) can be re-optimized in
``bundle_adjust`` using the GCP file written above as follows::

     bundle_adjust img.tif img.tsai img.gcp -o run/run --datum WGS84 \
       --inline-adjustments --robust-threshold 10000

It is suggested that this is avoided by default. One has to be a bit careful
when doing this optimization to ensure some corners are not optimized at the
expense of others. This is discussed in :numref:`camera_solve_gcp`.

See :numref:`kaguya_ba` regarding optimizing camera intrinsics.

.. _cam_gen_validation:

Validation
~~~~~~~~~~

It is strongly suggested to mapproject the image with the obtained
camera to verify if it projects where expected::

     mapproject dem.tif img.tif img.tsai img_map.tif

The output ``img_map.tif`` can be overlaid onto the hillshaded DEM in
``stereo_gui`` (:numref:`stereo_gui`).

Use ``cam_test`` program (:numref:`cam_test`) for sanity checks. This is 
particularly helpful when ``cam_gen`` is used to approximate a prior 
camera. Then these can be compared.

The ``sfm_view`` program (:numref:`sfm_view`) can be used to visualize the
cameras in orbit.

One can invoke ``orbitviz`` (:numref:`orbitviz`)::

     orbitviz img.tif img.tsai -o orbit.kml

to create a KML file that can then be opened in Google Earth. It will display
the cameras above the planet. 

.. _cam_gen_options:

Command-line options
~~~~~~~~~~~~~~~~~~~~

-o, --output-camera-file <string (default: "")>
    Specify the output camera file.

--camera-type <string (default: "pinhole")>
    Specify the output camera type. Options: ``pinhole``,  ``opticalbar``,
    ``linescan`` (:numref:`cam_gen_linescan`), ``rpc`` (:numref:`cam_gen_rpc`).

--lon-lat-values <string (default: "")>
    A (quoted) string listing numbers, separated by commas or spaces,
    having the longitude and latitude (alternating and in this
    order) of each image corner or some other list of pixels given
    by ``--pixel-values``. If the corners are used, they are traversed
    in the order (0, 0) (w, 0) (w, h), (0, h) where w and h are the
    image width and height.

--pixel-values <string (default: "")>
    A (quoted) string listing numbers, separated by commas or spaces,
    having the column and row (alternating and in this order) of
    each pixel in the raw image at which the longitude and latitude
    is known and given by ``--lon-lat-values``. By default this is
    empty, and will be populated by the image corners traversed as 
    mentioned at the earlier option.

--reference-dem <string (default: "")>
    Use this DEM to infer the heights above datum of the image corners.

--datum <string (default: "")>
    Use this datum to interpret the longitude and latitude, unless a
    DEM is given.
    
    Options:

    * WGS_1984
    * D_MOON (1,737,400 meters)
    * D_MARS (3,396,190 meters)
    * MOLA (3,396,000 meters)
    * NAD83
    * WGS72
    * NAD27
    * Earth (alias for WGS_1984)
    * Mars (alias for D_MARS)
    * Moon (alias for D_MOON)

--height-above-datum <float (default: 0.0)>
    Assume this height above datum in meters for the image corners
    unless read from the DEM.

--sample-file <string (default: "")>
    Read the camera intrinsics from this file. Required for optical bar cameras.
    See :numref:`kh9`, :numref:`file_format`, and :numref:`panoramic`.

--focal-length <float (default: 0.0)>
    The camera focal length. If ``--pixel-pitch`` is in millimeters, this 
    must be in millimeters as well.

--optical-center <float float (default: NaN NaN)>
    The camera optical center (horizontal and vertical components). If
    ``--pixel-pitch`` is in millimeters, this must be in millimeters as well. If
    not specified for pinhole cameras, it will be set to image center (half of
    image dimensions) times the pixel pitch. For an optical bar camera, this can
    be set together with ``--sample-file``.

--optical-bar-preset <string (default: "")>
    Write the design motion of an optical bar camera of this system: ``kh9``,
    ``kh4b``, or ``kh4a``. This sets the focal length, motion compensation
    factor, and velocity, and makes the camera center the one at mid-scan.
    Needs ``--optical-bar-camera``. See :numref:`cam_gen_opticalbar`.

--optical-bar-camera <string (default: "")>
    With ``--optical-bar-preset``, the camera of the system: ``forward`` or
    ``aft``.

--pixel-pitch <float (default: 0.0)>
    The camera pixel pitch, that is, the width of a pixel. It can be in millimeters,
    and then the focal length and optical center must be in millimeters as well.
    If set to 1, the focal length and optical center are in units of pixel. 

--distortion <string (default: "")>
    Distortion model parameters. It is best to leave this blank and have the
    program determine them. By default, the OpenCV `radial-tangential lens
    distortion
    <https://docs.opencv.org/3.4/dc/dbb/tutorial_py_calibration.html>`_ model is
    used. Then, can specify 5 numbers, in quotes, in the order k1, k2, p1, p2,
    k3. Also supported are the radial distortion model with 3 parameters, k1,
    k2, and k3, and the transverse model, which needs 20 values. The latter are the
    coefficients of a pair of polynomials of degree 3 in x and y. Only
    applicable when creating CSM Frame cameras. The default is zero distortion.
    See also ``--distortion-type``.

--distortion-type <string (default: "radtan")>
    Set the distortion type. Options: ``radtan``, ``radial``, ``transverse``.
    Only applicable when creating CSM Frame cameras (:numref:`cam_gen_frame`).

--csm-refit-distortion
    Refit only the lens distortion of an input CSM Frame camera to the type set
    by ``--distortion-type``, keeping the pose and other intrinsics fixed. See
    :numref:`csm_refit_dist` for details.

--csm-refit-pose
    Refit only the pose of an input CSM Frame camera, keeping all the intrinsics
    fixed. A new lens distortion can be transplanted in via ``--distortion`` (with
    ``--distortion-type``); the pose is then re-solved so the camera keeps imaging
    the same ground as the input. The orientation is free, and the position can be
    constrained with ``--camera-position-uncertainty``. Mutually exclusive with
    ``--csm-refit-distortion``. See :numref:`csm_refit_pose` for details.

--camera-position-uncertainty <string (default: "")>
    Constrain the camera position during ``--csm-refit-pose`` to stay within the
    given horizontal and vertical uncertainty (two values, in meters, as
    ``horiz,vert``). Without it, the position is free, and may drift in the
    projection-neutral gauge.

--camera-center <double double double (default: NaN NaN NaN)>
    The camera center in ECEF coordinates. If not set, the program will solve
    for it. If setting ``--refine-camera``, consider using ``--cam-ctr-weight``.
    See also ``--camera-center-llh``.

--camera-center-llh <double double double (default: NaN NaN NaN)>
    The camera center in longitude, latitude, and height above datum. See also: 
    ``--camera-center``. 
    
--refine-camera
    After a rough initial camera is obtained, refine it using least squares.
    This does not support distortion. For CSM Frame cameras, a more powerful
    solver is available, see option ``--refine-intrinsics``. Consider not 
    refining the camera here, but having ``bundle_adjust`` take in the camera
    as-is, together with GCP.

--refine-intrinsics <string (default: "")>
    Refine the camera intrinsics together with the camera pose. Specify, in
    quotes or with comma as separator, one or more of: ``focal_length``,
    ``optical_center``, ``other_intrinsics`` (same as ``distortion``).
    Also can set as ``all`` or ``none``. In the latter mode only the camera pose
    is optimized. Applicable only with option ``--input-camera`` and when
    creating a CSM Frame camera model (:numref:`cam_gen_frame`). 
        
--frame-index <string (default: "")>
    A file used to look up the longitude and latitude of image
    corners based on the image name, in the format provided by the
    SkySat video product.

--gcp-file <string (default: "")>
    If provided, save the image corner coordinates and heights in
    the GCP format to this file.

--gcp-std <double (default: 1.0)>
    The standard deviation for each GCP pixel, if saving a GCP file.
    A smaller value suggests a more reliable measurement, hence
    will be given more weight.

--input-camera <string (default: "")>
    Create a camera approximating this camera. See the examples above
    and in :numref:`skysat_stereo` for various applications.

--extrinsics <string (default: "")>
    Read a file having on each line an image name and the exterior orientation,
    and write one camera per image. Without ``--vendor``, the columns are
    longitude, latitude, height above datum, roll, pitch, and yaw
    (:numref:`cam_gen_extrinsics`). With ``--vendor``, the file follows that
    vendor's convention (:numref:`cam_gen_vendor`).

--vendor <string (default: "")>
    Interpret ``--extrinsics`` and ``--intrinsics`` using a vendor's convention.
    Only ``esri`` is supported: the positions are in a projected coordinate
    system (``--t_srs``) and the angles are omega, phi, and kappa referenced to
    the projected grid. Requires ``--extrinsics``, ``--output-dir``, ``--t_srs``,
    and either ``--intrinsics`` or ``--sample-file``. See :numref:`cam_gen_vendor`.

--intrinsics <string (default: "")>
    The interior-orientation (camera) file, parsed according to ``--vendor``. For
    ``esri``, the ESRI camera CSV (focal length, pixel size, principal point,
    image size). Alternatively use ``--sample-file`` (a sample .tsai).

--image-list <string (default: "")>
    With ``--vendor``, a file listing the input images (one per line), matched to
    the exterior-orientation records by file name. If not set, all records are
    used.

--output-dir <string (default: "")>
    With ``--vendor``, the directory where the per-image cameras are written. The
    list of written cameras, in the same order as the images, is saved as
    ``<output-dir>/camera_list.txt``, for use with ``bundle_adjust``.

--t_srs <string (default: "")>
    With ``--vendor``, the projected coordinate system (as a PROJ, WKT, or EPSG
    string) of the exterior-orientation positions, for example ``EPSG:32617``.

--cam-height <float (default: 0.0)>
    If both this and ``--cam-weight`` are positive, enforce that the output
    camera is at this height above datum.
    
--cam-weight <float (default: 0.0)>
    If positive, try to enforce the option ``--cam-height`` with this weight (a
    bigger weight means try harder to enforce).

--cam-ctr-weight <float (default: 0.0)>
    If positive, try to enforce that during camera refinement the camera center
    stays close to the initial value (a bigger weight means try harder to
    enforce this, a value like 1000 is good enough).

-t, --session-type <string (default: "")>
    Select the input camera model type. Normally this is auto-detected,
    but may need to be specified if the input camera model is in
    XML format. See :numref:`ps_options` for options.

--bundle-adjust-prefix <string (default: "")>
    Use the camera adjustment obtained by previously running
    bundle_adjust when providing an input camera.

--linescan-crop <integer integer (default: -1 -1)>
    Crop a linescan camera to the given starting line and number of
    lines, and remove the positions and orientations not needed for
    these lines. The starting line is 0-based. Write a CSM camera.
    Requires ``--camera-type linescan`` and ``--input-camera``. See
    :numref:`cam_gen_linescan_crop`.

--linescan-crop-margin <integer (default: 0)>
    With ``--linescan-crop``, also keep the positions and orientations
    needed for this many lines before the first line and after the last line
    of the cropped image.

--linescan-intrinsics-from <string (default: "")>
    Replace the intrinsics of the input CSM linescan camera with those of
    this CSM linescan camera of the same sensor, and rotate the
    orientations so each pixel sees the same ground. Positions and times
    are kept. Write a CSM camera. Requires ``--camera-type linescan`` and
    ``--input-camera``. See :numref:`cam_gen_linescan_intrinsics`, and an
    example in :numref:`aster_rig`.

--threads <integer (default: 0)>
    Select the number of threads to use for each process. If 0, use
    the number of threads set in ~/.vwrc, or the number of cores if
    not set there (:numref:`vwrc`).
 
--cache-size-mb <integer (default = 1024)>
    Set the system cache size, in MB.

--tile-size <integer (default: 256 256)>
    Image tile size used for multi-threaded processing.

--no-bigtiff
    Tell GDAL to not create BigTiff files.

--tif-compress <None|LZW|Deflate|Packbits (default: LZW)>
    TIFF compression method.

-v, --version
    Display the version of software.

-h, --help
    Display this help message.
