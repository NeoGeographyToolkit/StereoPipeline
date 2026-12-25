.. _gcp_gen:

gcp_gen
-------

This program creates ground control points (GCP, :numref:`bagcp`) given a raw
camera image, orthoimage, and DEM. The GCP can then be used to initialize or
constrain a camera model for the camera image. This is a very quick and
convenient way of creating cameras that avoids full Structure-from-Motion
(:numref:`sfm`).

The approach is to find interest point matches between the camera image (which
does not have a georeference) and orthoimage (which does), infer the geolocation
of those points from the orthoimage, and their elevation from the DEM. Matches
can also be found with the help of a mapprojected image and with externally
computed matches (:numref:`gcp_gen_ext_match`).

The context and next steps after using this program are discussed in
:numref:`camera_solve_gcp`.

See the related program named ``dem2gcp`` (:numref:`dem2gcp`).

A full workflow, from matching images to a lidar reference to the bundle
adjustment of many images with few GCP, is in :numref:`lidar_registration`.

Examples
~~~~~~~~

::

    gcp_gen                           \
      --camera-image camera_image.tif \
      --ortho-image ortho_image.tif   \
      --dem dem.tif                   \
      --individually-normalize        \
      --gcp-sigma 1.0                 \
      --output-prefix run/run         \
      --output-gcp gcp.gcp

If given several images, the program should be invoked individually
for each image, thus creating several GCP files. 

For certain datasets, the SIFT interest point detection (method 1) and a smaller
RANSAC threshold turned out to work better. Here's an alternative invocation,
also with more interest points per tile::

    gcp_gen                           \
      --ip-detect-method 1            \
      --inlier-threshold 50           \
      --gcp-sigma 1.0                 \
      --ip-per-tile 1000              \
      --ip-per-image 0                \
      --individually-normalize        \
      --camera-image camera_image.tif \
      --ortho-image ortho_image.tif   \
      --dem dem.tif                   \
      --output-prefix run/run         \
      --output-gcp gcp.gcp

In some cases, ``--ip-detect-method 2`` (ORB) worked out better than SIFT.

This program produces a match file at the output prefix location, which will
be reused next time the program is run with the same inputs. 

For difficult setups consider mapprojecting the camera image (:numref:`gcp_adv`).

A couple of detailed applications of this program for registration are shown in
:numref:`change3` (Chang'e 3) and :numref:`junocam` (JunoCam).

.. _gcp_adv:

Advanced usage
~~~~~~~~~~~~~~

If the extent of the raw camera image is very different than the orthoimage,
or if the camera image appears to be a mirror-flipped version of the orthoimage,
this program can fail. 

In that case, it is recommended to mapproject (:numref:`mapproject`) the raw
camera image onto a DEM, and pass in the mapprojected image as a helper to this
tool, with the option::

    --mapproj-image mapproj_image.tif

If needed, both the mapprojected image and orthoimage can be cropped first to a
shared area.

If the camera image and orthoimage have very different ranges of pixel values,
use the option ``--individually-normalize``. 

It is preferred that these images have similar lighting conditions and
similar-enough resolutions.

This invocation will look up the DEM and camera model from the mapprojected
image's metadata, so these must be available.

If no luck, manual selection of interest points can be invoked
(:numref:`creatinggcp`).

.. _gcp_gen_ext_match:

Externally computed matches
~~~~~~~~~~~~~~~~~~~~~~~~~~~

This program can read interest point matches produced by other tools, such as
dense stereo correlation (:numref:`correlator-mode`) or a third-party
(for example, learning-based) feature matcher. Matching often works better
between the mapprojected camera image and the orthoimage than between the raw
image and the orthoimage, as mapprojection removes most of the differences in
perspective, scale, and orientation.

When the option ``--mapproj-image`` is set, the matches are between the
mapprojected image (first) and the orthoimage (second). This program then
projects the matches from the mapprojected image back to the raw camera image,
with the camera and DEM recorded in the mapprojected image's metadata. The
written GCP refer to raw camera image pixels.

The match file can be in plain text (:numref:`txt_match`), with the option
``--matches-as-txt``. Each line has the values::

    x1 y1 unc1 x2 y2 unc2

where ``x1 y1`` is a pixel in the mapprojected image and ``x2 y2`` is the
matching pixel in the orthoimage (column and row, starting from 0). The
uncertainties must be positive, but are not used here. The GCP sigma is set with
``--gcp-sigma``.

It is convenient to mapproject the camera image onto the grid of the orthoimage,
with the option ``--ref-map``, so the two images have the same projection and
pixel size::

    mapproject                  \
      --ref-map ortho_image.tif \
      dem.tif                   \
      camera_image.tif          \
      camera.tsai               \
      mapproj_image.tif

This needs build 2026/12 or later (:numref:`release`).

The external matcher is then run on ``mapproj_image.tif`` and
``ortho_image.tif``, with its results saved in the above format, for example, in
``matches.txt``. Then run::

    gcp_gen                             \
      --camera-image camera_image.tif   \
      --ortho-image ortho_image.tif     \
      --dem dem.tif                     \
      --mapproj-image mapproj_image.tif \
      --match-file matches.txt          \
      --matches-as-txt                  \
      --gcp-sigma 1.0                   \
      --output-prefix run/run           \
      --output-gcp gcp.gcp

Instead of ``--match-file``, the match file can be placed at the output prefix,
named per the convention in :numref:`ba_match_files`, and it will be picked up.

The DEM passed in should be the same as the one used for mapprojection. Plain
text match files are supported as of build 2026/02 (version 3.7.0 and later).

To produce tie points (rather than GCP) among several camera images from
externally computed matches between their mapprojected versions, see
:numref:`txt_map_match`.

.. _gcp_gen_dense:

Dense matches
~~~~~~~~~~~~~

Dense matches can be made with ASP itself, by correlating the mapprojected
image and the orthoimage (:numref:`correlator-mode`), then sampling the
disparity (:numref:`dense_ip`). The two images should first be cropped to a
shared area. The census transform (``--cost-mode 3``, :numref:`stereodefault`)
is robust to lighting differences, which is helpful with historical images.
Example::

    parallel_stereo                      \
      --correlator-mode                  \
      --stereo-algorithm asp_mgm         \
      --cost-mode 3                      \
      --subpixel-mode 9                  \
      --num-matches-from-disparity 10000 \
      mapproj_image.tif                  \
      ortho_image.tif                    \
      run_corr/run

The resulting match file, ``run_corr/run-disp-mapproj_image__ortho_image.match``,
is passed to this program with ``--match-file``, together with
``--mapproj-image``, as in :numref:`gcp_gen_ext_match`.
    
Validation
~~~~~~~~~~

Run ``stereo_gui``::

  stereo_gui camera_image.tif ortho_image.tif \
    run/run-camera_image__ortho_image.match

to inspect the produced match file (see also :numref:`stereo_gui_view_ip`). It
should show correctly the correspondences. The GCP file can be inspected in
``stereo_gui`` as well (:numref:`stereo_gui_vwip_gcp`).
    
The images and GCP files can be passed together to ``bundle_adjust`` to refine,
transform, or initialize the camera models (:numref:`ba_use_gcp`). When many GCP
are created, the option ``--max-gcp-to-tri-points-ratio`` can keep them balanced
against the triangulated points (:numref:`gcp_vs_tri`).

Then, ``mapproject`` (:numref:`mapproject`) can be invoked with the camera
image, updated camera (or the original camera with the option
``--bundle-adjust-prefix``), and the DEM. The resulting orthoimage can be
overlaid on top of the original orthoimage in ``stereo_gui``
(:numref:`stereo_gui`) to visually inspect the agreement.

Alternatively, the residuals for each GCP can be inspected in the
``pointmap.csv`` files produced by ``bundle_adjust``
(:numref:`ba_err_per_point`).
 
Command-line options
~~~~~~~~~~~~~~~~~~~~

--camera-image <string (default: "")>
    The camera image.
    
--ortho-image <string (default: "")>
    The ortho image to geolocate the interest points in.
  
--dem <string (default: "")>
    The DEM to infer the elevations from.
    
--output-gcp, -o <string (default: "")>
    The output GCP file.

--output-prefix <string (default: "")>
    Save the intermediate data, including match files, in this directory. This
    will cache any matches found, and those will be used to create the GCP file.
    The match file needs to be deleted if desired to recompute it.

--gcp-sigma <double (default: 1.0)>
    The sigma (uncertainty, in meters) to use for the GCPs (:numref:`bagcp`). A
    smaller sigma suggests a more accurate GCP. See also option
    ``--fix-gcp-xyz`` in ``bundle_adjust`` (:numref:`ba_options`).
    
--ip-per-image <integer (default: 20000)>
    How many interest points to detect in each image (the resulting number of
    matches will be much less).

--ip-per-tile <integer (default: 0)>
    How many interest points to detect in each 1024^2 image tile (default:
    automatic determination). This is before matching. Not all interest points
    will have a match. See also ``--matches-per-tile``.

--matches-per-tile <integer (default: 0)>
    How many interest point matches to compute in each image tile (of size
    normally 1024^2 pixels). Use a value of ``--ip-per-tile`` a few times larger
    than this. See also ``--matches-per-tile-params``.
    
--matches-per-tile-params <int int (default: 1024 1280)>
    To be used with ``--matches-per-tile``. The first value is the image tile
    size for both images. A larger second value allows each right tile to
    further expand to this size, resulting in the tiles overlapping. This may be
    needed if the homography alignment between these images is not great, as
    this transform is used to pair up left and right image tiles.
  
--individually-normalize
    Individually normalize the input images instead of using common
    values.

--matches-as-txt
    Read and write match files as plain text instead of binary. See
    :numref:`txt_match`.

--num-ransac-iterations <integer (default: 1000)>
    How many iterations to perform in RANSAC when finding interest point matches.

--inlier-threshold <double (default: 0.0)>
    The inlier threshold (in pixels) to separate inliers from outliers when
    computing interest point matches. A smaller threshold will result in fewer
    inliers. The default is auto-determined.

--ip-detect-method <integer (default: 0)>
    Choose an interest point detection method from: 0 = OBAloG
    (:cite:`jakkula2010efficient`), 1 = SIFT (from OpenCV), 2 = ORB (from
    OpenCV), 3 = AKAZE (from OpenCV), 4 = BRISK (from OpenCV), 5 = KAZE (from
    OpenCV). The SIFT method, unlike OBALoG, produces interest points that are
    accurate to subpixel level. The AKAZE and KAZE methods use nonlinear
    diffusion and can find more stable interest points on low-contrast imagery.
    Remove any existing ``.vwip`` files before recomputing interest points with
    a different method. See also :numref:`custom_ip`.

--min-matches <integer (default: 10)>
    Set the minimum number of inlier matches between images for successful
    matching.
    
--nodata-value <float (default: NaN)>
    Pixels with values less than or equal to this number are treated
    as no-data. This overrides the no-data values from input images.

--match-file <string (default: "")>
    If set, use this match file instead of creating one. If
    ``--mapproj-image`` is set, the matches must be between the mapprojected
    image and the orthoimage, and are projected back to the raw camera image.
    Use ``--matches-as-txt`` for a plain-text file. See
    :numref:`gcp_gen_ext_match`.

-v, --version
    Display the version of software.

-h, --help
    Display this help message.
