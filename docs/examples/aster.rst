.. _aster:

ASTER
-----

`Advanced Spaceborne Thermal Emission and Reflection Radiometer
<https://en.wikipedia.org/wiki/Advanced_Spaceborne_Thermal_Emission_and_Reflection_Radiometer>`_ (ASTER)
is a Japanese instrument. ASP can process ASTER Level 1A VNIR images. These are
acquired with a stereo rig consisting of two cameras, pointing nadir and back. The
orbit is sun-synchronous, at an elevation of 705 km. The ground sample distance is 15
meters/pixel. 

See a `ready-made ASTER example
<https://github.com/NeoGeographyToolkit/StereoPipelineSolvedExamples/releases/tag/ASTER>`_.
It has the input images and cameras, ASP outputs, and instructions for how to
run it. Also see a `workbook with illustrations
<https://nbviewer.org/github/uw-cryo/asp_plot/blob/main/notebooks/ASTER/aster_with_mapprojection.ipynb>`_.

A runnable ASTER stereo tutorial notebook, which can be launched in a GitHub
Codespace, is provided by the UW `asp_tutorials
<https://github.com/uw-cryo/asp_tutorials/blob/master/tutorials/example-aster_stereo_reconstruction.ipynb>`_
repository.

ASP can correct for the jitter in these cameras (:numref:`jitter_aster`).

.. _aster_fetch:

Fetching the data
^^^^^^^^^^^^^^^^^
 
ASTER satellite images are freely available from: 

  https://search.earthdata.nasa.gov/search

When visiting that page, select a region on the map, search for ``AST_L1A,`` and
choose ``ASTER L1A Reconstructed Unprocessed Instrument Data V004``. 

If too many results are shown, narrow down the choices by using a range in time
or deselecting unwanted items manually. Examining the data thumbnails is
helpful, to exclude those with clouds, etc. Then click to download.

As of end of 2025, the products can only be downloaded in the HDF-EOS format,
which requires an ASP build from 2026-01 or later (:numref:`release`).

Note that some datasets may not contain the bands 3B and 3N needed for stereo. 

The EarthData web site also offers pre-existing ASTER Global DEM (GDEM)
products. 

Data preparation
^^^^^^^^^^^^^^^^

In this example we will use the dataset::

  AST_L1A_00404012022185436_20250920182851.hdf
  
around the San Luis Reservoir in Northern California. 

This dataset contains all image data and metadata in single .hdf file. It can be
extracted with ``aster2asp`` (:numref:`aster2asp`) as::

 aster2asp input.hdf -o out
 
Older V003 datasets were provided as zipped files containing data directories
with TIFF images and metadata as text files. In that case, after the data is
extracted, the preparation command is::

     aster2asp dataDir -o out

In either case, four files would be produced, named::

     out-Band3N.tif out-Band3B.tif out-Band3N.xml out-Band3B.xml

We refer again to the tool's documentation page regarding details of how
these files were created.

Open the images in ``stereo_gui`` (:numref:`stereo_gui`) as::

    stereo_gui out-Band3N.tif out-Band3B.tif 

and ensure that they are of good quality, or else get another dataset. 

Stereo with raw images
^^^^^^^^^^^^^^^^^^^^^^

As of build 2026/3 (:numref:`release`), ASTER data are always processed with the
CSM model (:numref:`csm`).

Run ``parallel_stereo`` (:numref:`parallel_stereo`)::

     parallel_stereo -t aster         \
       --stereo-algorithm asp_mgm     \
       --subpixel-mode 9              \
        out-Band3N.tif out-Band3B.tif \
        out-Band3N.xml out-Band3B.xml \
        out_stereo/run

This uses the ``asp_mgm`` algorithm, which is the most accurate algorithm ASP
has. One can also try the option ``--subpixel-mode 2`` which will be much slower
but produce better results.

See :numref:`nextsteps` for a discussion about various stereo algorithms and
speed-vs-quality choices.

This is followed by DEM creation with ``point2dem`` (:numref:`point2dem`)::

     point2dem -r earth --auto-proj-center \
       out_stereo/run-PC.tif

This will create a DEM named ``out_stereo/run-DEM.tif`` using an auto-guessed
local UTM or polar stereographic projection (:numref:`point2dem_proj`), with an
auto-guessed resolution (about 15 m / pixel, the image ground sample distance).

Visualize the DEM with ``stereo_gui`` (:numref:`stereo_gui`)::

    stereo_gui --hillshade out_stereo/run-DEM.tif

Stereo with mapprojected images
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

To improve the results for steep terrain, one may consider doing stereo as
before, followed by mapprojection onto a coarser and smoother version of the
obtained DEM, and then redoing stereo with mapprojected images (per the
suggestions in :numref:`mapproj-example`).

Initial stereo::

    parallel_stereo -t aster         \
      --stereo-algorithm asp_mgm     \
      --subpixel-mode 9              \
       out-Band3N.tif out-Band3B.tif \
       out-Band3N.xml out-Band3B.xml \
       out_stereo/run

Create a low-resolution smooth DEM at 200 meters/pixel::

    point2dem -r earth --auto-proj-center \
      --tr 200 out_stereo/run-PC.tif      \
      -o out_stereo/run-200m

Mapproject onto this DEM at 15 meters/pixel::

    mapproject --tr 15               \
      out_stereo/run-200m-DEM.tif    \
      out-Band3N.tif out-Band3N.xml out-Band3N_proj.tif
    mapproject --tr 15               \
      out_stereo/run-200m-DEM.tif    \
      out-Band3B.tif out-Band3B.xml out-Band3B_proj.tif
     
Run parallel_stereo with the mapprojected images::

    parallel_stereo -t aster                  \
      --stereo-algorithm asp_mgm              \
      --subpixel-mode 9                       \
      out-Band3N_proj.tif out-Band3B_proj.tif \
      out-Band3N.xml out-Band3B.xml           \
      out_stereo_proj/run                     \
      out_stereo/run-200m-DEM.tif

Create the final DEM::

    point2dem -r earth --auto-proj-center \
      out_stereo_proj/run-PC.tif

It is very important to use the same resolution (option ``--tr``) for both
images when mapprojecting. That helps making the resulting images more similar
and reduces the processing time (:numref:`mapproj-res`). 

One could consider mapprojecting at a higher resolution, for example, at 10
meters/pixel.

It is suggested to also create and inspect the triangulation error image
(:numref:`point2dem`). If it is large (comparable to ground sample distance),
the cameras should be bundle-adjusted first (:numref:`bundle_adjust`).

See :numref:`aster_jitter_intersection_err` for an illustration.

Stereo with ortho-ready L1B images
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

ASTER L1B images are also available. These are produced by projecting L1A images
onto the WGS84 ellipsoid at zero elevation. ASTER L1B images can be processed
with ASP using the workflow for ortho-ready images (:numref:`mapproj_ortho`).

Invoke ``parallel_stereo`` with the L1B images (already mapprojected), L1A
cameras, output prefix, and the option ``--ortho-heights 0 0``. The results are
nearly the same as obtained with L1A images.

.. _aster_csm:

The CSM model
^^^^^^^^^^^^^

An ASTER camera model consists of a sequence of satellite position samples and a
set of camera directions (sight vectors, in world coordinates), sampled at about
a dozen image rows and columns.

ASP fits a CSM linescan model (:numref:`csm`) on-the-fly to the ASTER sight
vectors and satellite positions. Instead of a set of directions on a grid, there
is one camera orientation at each satellite position sample. This enables
solving for jitter in ASTER cameras (:numref:`jitter_aster`).

The CSM model is produced by optimizing the optical center, focal length, and
camera orientations, to fit best the provided ASTER sight vectors. No ground
information is used, or stereo pair knowledge. The satellite positions do not
change.

The bundle adjustment program (:numref:`bundle_adjust`) will optimize and save
the produced CSM models (:numref:`csm_state`). To save the best-fit CSM models
with no further refinement, invoke this tool with zero iterations.

The CSM model may be further refined by tying together multiple datasets and
using ground constraints (:numref:`kaguya_ba`).

.. _aster_rpc:

Using the RPC model
^^^^^^^^^^^^^^^^^^^

ASTER XML files also contain RPC coefficients. These can be used with
``-t rpc`` (:numref:`rpc`) instead of ``-t aster``. The RPC model is an
approximation and less accurate than the exact linescan model described above.
Use the exact model (``-t aster``) for best results.

.. _aster_rig:

Modeling ASTER as a rig
^^^^^^^^^^^^^^^^^^^^^^^

The nadir (3N) and backward-looking (3B) cameras of ASTER are on one
satellite, so at any time their poses differ by a fixed transform. When solving
for jitter (:numref:`jitter_aster`), this can be enforced with a rig
(:numref:`jitter_rig`), instead of solving for the two cameras separately. Here
this is done for a strip of 20 consecutive scenes, and compared with the result
without the rig.

Data
~~~~

The scenes were found with a search of NASA's CMR catalog for daytime passes
over the Great Basin with little cloud. They are from a pass on August 24, 2001,
at about 18:50 UTC, going from central Idaho (44.7 degrees north) to the Mojave
desert (34.7 degrees north). The scene ids (the acquisition time, as hours,
minutes, and seconds) are::

  185016 185025 185034 185043 185052 185101 185110
  185118 185127 185136 185145 185154 185203 185211
  185220 185229 185238 185247 185256 185304

The L1A granule for scene ``185016`` is ``AST_L1A_00408242001185016``, and
similarly for the others. These were fetched as in :numref:`aster_fetch`.

The reference terrain is the Copernicus 30 m DEM (:numref:`initial_terrain`),
converted to be relative to the WGS84 ellipsoid with ``dem_geoid``
(:numref:`dem_geoid`), and regridded to UTM zone 11 at 30 m. It is called
``ref.tif`` below. A copy blurred with ``dem_mosaic --dem-blur-sigma 2`` is
called ``ref_blur.tif``, and is used for mapprojection.

How the two cameras pair up in time
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The 3N and 3B images of a scene see the same ground, and form a stereo pair.
They are not acquired at the same time. The backward camera sees a spot about
54 seconds after the nadir camera does. A scene takes about 9 seconds for the
nadir camera, so the 3B image of scene *k* is acquired at the same time as the
3N images of scenes *k + 6* and *k + 7*.

For example, the 3B image of scene ``185101`` is acquired from 97.8 to 109.7
seconds after the start of the pass. At that time the nadir camera was acquiring
scene ``185154`` (97.3 to 106.5 seconds) and then ``185203`` (106.1 to 115.3
seconds). Consecutive nadir images overlap by about 0.4 seconds, so together
they give an uninterrupted record of the poses.

With a rig, the 3N camera is the reference sensor. For each time, the pose of
a 3B camera is found from the 3N camera acquired at that time, and the rig
transform. That requires the times in the cameras to be accurate. ``aster2asp``
records the true observation times as of build 2026/12 (:numref:`release`).

The last 3B images of a strip are acquired after the last 3N image. They are
not covered in time by the 3N cameras, and they are not used with the rig. For
this strip, that is the 3B images of the last 7 scenes, so the rig is used with
20 nadir images and 13 backward images.

Preparation
~~~~~~~~~~~

Each scene is extracted with ``aster2asp`` (:numref:`aster2asp`), with the scene
id as the output prefix::

  for id in 185016 185025 ... 185304; do
    aster2asp AST_L1A_004*${id}*.hdf -o img/$id
  done

This creates ``img/185016-Band3N.tif``, ``img/185016-Band3N.xml``, etc.

All images are mapprojected at 15 m onto ``ref_blur.tif`` (:numref:`mapproject`),
and are bundle-adjusted together, with matches found between the mapprojected
images (:numref:`mapip`), and constraints to keep the triangulated points near
the reference DEM and the cameras near their initial positions::

  bundle_adjust -t aster                       \
    --image-list images.txt                    \
    --camera-list cameras.txt                  \
    --mapprojected-data-list mapproj.txt       \
    --auto-overlap-params "ref_blur.tif 15"    \
    --ip-per-tile 2000                         \
    --matches-per-tile 1000                    \
    --heights-from-dem ref.tif                 \
    --heights-from-dem-uncertainty 50          \
    --camera-position-uncertainty 50,50        \
    --remove-outliers-params '75 3 3 10'       \
    --num-passes 2                             \
    --num-iterations 100                       \
    -o ba/run

The adjusted cameras are saved in the CSM format (:numref:`csm_state`), as
``ba/run-185016-Band3N.adjusted_state.json``, etc.

Stereo and evaluation
~~~~~~~~~~~~~~~~~~~~~

Each scene is processed with stereo with mapprojected images, as in
:numref:`jitter_aster`. Dense matches are saved for the jitter solver::

  parallel_stereo -t csm                       \
    --stereo-algorithm asp_mgm                 \
    --subpixel-mode 9                          \
    --num-matches-from-disparity 50000         \
    map/185101-Band3N.tif                      \
    map/185101-Band3B.tif                      \
    ba/run-185101-Band3N.adjusted_state.json   \
    ba/run-185101-Band3B.adjusted_state.json   \
    stereo/185101/run                          \
    ref_blur.tif

  point2dem --t_srs EPSG:32611                 \
    --tr 30                                    \
    --errorimage                               \
    stereo/185101/run-PC.tif

The DEMs are mosaicked with ``dem_mosaic`` (:numref:`dem_mosaic`), and compared
with the reference DEM with ``geodiff`` (:numref:`geodiff`). The horizontal
misregistration is measured by correlating the hillshades of the two DEMs
with the correlator mode (:numref:`correlator-mode`), as in :numref:`dem2gcp`.

.. figure:: ../images/aster_rig_ba.png
   :name: aster_rig_ba_fig

   The 20 stereo DEMs after bundle adjustment, averaged to 240 m. Top: the DEM
   minus the reference DEM. Bottom: the triangulation error. The strip is
   rotated to be horizontal, with north on the left. Jitter shows up as bands
   across the strip, in both. At the full 30 m resolution, the difference has a
   median of 1.3 m and an NMAD of 5.7 m, and the triangulation error has a
   median of 2.2 m.

.. figure:: ../images/aster_rig_ba_dxdy.png
   :name: aster_rig_ba_dxdy_fig

   The horizontal misregistration of the same DEMs relative to the reference
   DEM, in pixels of the 30 m DEM grid, along the east (top) and south (bottom)
   directions. Rotated as above. The medians are -0.2 and -0.1 pixels, and the
   NMAD is 0.5 pixels.

Shared intrinsics
~~~~~~~~~~~~~~~~~

``aster2asp`` fits a model to each scene separately, so the cameras of the same
sensor end up with slightly different intrinsics. The differences are absorbed
by the orientations, and then a rig cannot fit them. Here this made the rig
result much worse (an NMAD of 44 m).

The cameras of each sensor are given the intrinsics of one reference camera of
that sensor with ``cam_gen`` (:numref:`cam_gen_linescan_intrinsics`). Here the
references are the 3N camera of scene ``185304`` and the 3B camera of scene
``185101``::

  cam_gen --camera-type linescan                         \
    img/185016-Band3N.tif                                \
    --input-camera ba/run-185016-Band3N.adjusted_state.json \
    --linescan-intrinsics-from                           \
      ba/run-185304-Band3N.adjusted_state.json           \
    -o shared/run-185016-Band3N.adjusted_state.json

and the same for the other cameras. The largest change in a pixel ray was 0.06
pixels.

Solving for jitter, without and with the rig
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The jitter solver needs the images and cameras to follow its naming convention
for rigs (:numref:`jitter_rig`). All images of the strip must have the same
group name, followed by the sensor name. Here the images and cameras are linked
as ``in/strip-Band3N-185016.tif``, ``in/strip-Band3N-185016.json``, etc. The
text after the sensor name, the scene id, keeps the names unique. The match
files are renamed in the same way.

The rig configuration (:numref:`rig_config`) has the two sensors with nominal
intrinsics, as those come from the cameras::

  ref_sensor_name: Band3N

  sensor_name: Band3N
  focal_length: 1
  optical_center: 0 0
  distortion_coeffs:
  distortion_type: no_distortion
  image_size: 4100 4200
  distorted_crop_size: 4100 4200
  undistorted_image_size: 4100 4200
  ref_to_sensor_transform: 1 0 0 0 1 0 0 0 1 0 0 0
  depth_to_image_transform: 1 0 0 0 1 0 0 0 1 0 0 0
  ref_to_sensor_timestamp_offset: 0

  sensor_name: Band3B
  focal_length: 1
  optical_center: 0 0
  distortion_coeffs:
  distortion_type: no_distortion
  image_size: 5000 5400
  distorted_crop_size: 5000 5400
  undistorted_image_size: 5000 5400
  ref_to_sensor_transform: 1 0 0 0 1 0 0 0 1 0 0 0
  depth_to_image_transform: 1 0 0 0 1 0 0 0 1 0 0 0
  ref_to_sensor_timestamp_offset: 0

The rig transform is computed from the cameras, so its value above does not
matter.

The orbit constraints (:numref:`jitter_orbit`) hold the cameras of the strip on
one smooth orbit. Without the rig, the orbital group list has all the images.
With the rig, it has only the 3N images, as the 3B cameras follow them through
the rig. The command is::

  jitter_solve                                 \
    --image-list images.txt                    \
    --camera-list cameras.txt                  \
    --match-files-prefix matches/run           \
    --max-pairwise-matches 1000000             \
    --max-initial-reprojection-error 10        \
    --num-iterations 50                        \
    --num-lines-per-position 1000              \
    --num-lines-per-orientation 100            \
    --heights-from-dem ref.tif                 \
    --heights-from-dem-uncertainty 50          \
    --anchor-dem ref.tif                       \
    --anchor-dem-uncertainty 50                \
    --num-anchor-points 25000                  \
    --max-anchor-points-to-tri-points-ratio 1  \
    --num-anchor-points-extra-lines 1000       \
    --camera-position-uncertainty 50,50        \
    --orbital-group-list group.txt             \
    --orbit-uncertainty 10,10                  \
    --orbit-along-track-uncertainty 5,5        \
    --orbit-curve-uncertainty 10,10            \
    --orbit-continuity-uncertainty 1           \
    --rig-config rig.txt                       \
    --fix-rig-translations                     \
    -o jitter/run

Without the rig, the last two options are omitted. The matches are the dense
stereo matches of each scene, plus the bundle adjustment matches between
scenes.

The option ``--orbit-continuity-uncertainty`` keeps consecutive 3N cameras in
agreement where they overlap in time. That matters with the rig, as a 3B image
takes its poses from two 3N cameras. Without it, the two 3N cameras differed by
up to 9 m at the same time, and the 3B poses jumped there. With it, the
difference is under 0.2 m.

With the rig, the 3B images not covered in time by the 3N images are not used,
with a warning for each. The pose samples of a camera extend a little past its
first and last image lines. These may be extrapolated from the 3N cameras up to
``--bracket-len`` seconds (0.6 by default).

Results
~~~~~~~

Stereo is redone with the cameras from each run, for the 13 scenes that have
both images with the rig.

.. figure:: ../images/aster_rig_jitter.png
   :name: aster_rig_jitter_fig

   The 13 stereo DEMs after jitter correction, minus the reference DEM, without
   the rig (top) and with it (middle), and the DEM with the rig minus the one
   without (bottom). Averaged to 240 m, and rotated as above. The bands across
   the strip are mostly gone in both. The two differ in weaker bands of a
   couple of meters.

The statistics of the DEM minus the reference DEM, and the median of the
triangulation error, at the full 30 m resolution, over the 13 scenes, are:

====================  ======  ======  ==========  ==========
Cameras               Median  NMAD    95% of abs  Tri. error
====================  ======  ======  ==========  ==========
Bundle adjustment     1.30 m  5.59 m  13.5 m      1.90 m
Jitter, without rig   0.27 m  3.46 m  11.0 m      0.82 m
Jitter, with rig      0.51 m  3.57 m  11.1 m      0.85 m
====================  ======  ======  ==========  ==========

Jitter correction reduces the bands across the strip. The rig result is close to
the one without the rig. The two DEMs differ by an NMAD of 0.75 m, and the one
with the rig is about 0.2 m higher. The horizontal misregistration is the same
for both, under 0.25 pixels.

The rig has half as many free poses, as the 3B cameras follow the 3N ones. Its
result here is not better than without it, but it is more constrained, which may
help where the matches are weak.

The 3N images at the end of the strip where the 3B camera lags are tied to the
rest only through the rig. Their last few seconds are constrained only by the
orbit constraints, the anchor points, and the reference DEM. The results are
best in the middle of the strip.
