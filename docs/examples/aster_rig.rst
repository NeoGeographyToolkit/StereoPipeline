.. _aster_rig:

Modeling ASTER as a rig
-----------------------

The ASTER instrument (:numref:`aster`) has two cameras on a rig, one pointing
nadir and the other backward.

This example shows how to solve for jitter (:numref:`jitter_solve`) in a
collection of consecutive ASTER scenes, with the nadir and backward cameras
modeled as a rig. The rig constraint is enforced only at the times when both
cameras acquire images. Hence, for a sequence of consecutive stereo pairs, it
does not apply to some of the earliest and latest images.

The results are compared with those obtained without the rig constraint.

The rig
~~~~~~~

.. figure:: ../images/aster_rig_schematic.png
   :name: aster_rig_schematic_fig

   A schematic of ASTER as a rig. It shows 10 consecutive stereo pairs. The
   satellite moves to the right. At each position the nadir camera looks down
   (blue), and the backward camera looks back (orange), at ground the nadir
   camera saw earlier. Where both cameras acquire images at the same time
   (filled squares), the rig ties them. The first nadir images and the last
   backward images (hollow squares) have no matching image in the rig. The
   timing is described in :numref:`aster_rig_timing`.

Data
~~~~

The scenes are from a pass over the Great Basin on August 24, 2001, at about
18:50 UTC, going from central Idaho (44.7 degrees north) to the Mojave desert
(34.7 degrees north). The scene ids, which are the acquisition times as hours,
minutes, and seconds, are::

  185016 185025 185034 185043 185052 185101 185110
  185118 185127 185136 185145 185154 185203 185211
  185220 185229 185238 185247 185256 185304

The L1A granule for scene ``185016`` is ``AST_L1A_00408242001185016``, and
similarly for the others. They were fetched as in :numref:`aster_fetch`.

The reference terrain is the Copernicus 30 m DEM for the desired area
(:numref:`initial_terrain`). Its heights are relative to the EGM2008 geoid, so
it is converted to be relative to the WGS84 ellipsoid with ``dem_geoid
--reverse-adjustment`` (:numref:`dem_geoid`). It is then regridded to UTM zone
11 at 30 m with ``gdalwarp`` (:numref:`gdal_tools`) , with cubic spline
interpolation. It is called ``ref.tif`` below.

The images are mapprojected onto a blurred copy of this DEM, ``ref_blur.tif``,
which has fewer artifacts at steep slopes. It is made with ``dem_mosaic
--dem-blur-sigma 2`` (:numref:`dem_mosaic`).

.. _aster_rig_timing:

How the two cameras pair up in time
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The nadir (3N) and backward (3B) images of a scene see the same ground, and form
a stereo pair. They are not acquired at the same time. The backward camera sees
a spot about 54 seconds after the nadir camera does. A scene takes about 9
seconds for the nadir camera, so the 3B image of scene *k* is acquired at the
same time as the 3N images of scenes *k + 6* and *k + 7*.

For example, the 3B image of scene ``185101`` is acquired from 97.8 to 109.7
seconds after the start of the pass. At that time the nadir camera was acquiring
scene ``185154`` (97.3 to 106.5 seconds) and then ``185203`` (106.1 to 115.3
seconds). Consecutive nadir images overlap by about 0.4 seconds, so together
they give an uninterrupted record of the poses.

With a rig, the 3N camera is the reference sensor. For each time, the pose of a
3B camera is found from the 3N camera acquired at that time, and the rig
transform. That requires the times in the cameras to be accurate. The
:ref:`aster2asp` program records the true observation times as of build 2026/12
(:numref:`release`).

The last 3B images of a collection are acquired after the last 3N image. They
are not covered in time by the 3N cameras, so they cannot be tied to them. These
are solved for without the rig constraint, as if there were no rig. That relies
on the usual constraints on the camera positions and orientations, and on the
reference DEM and anchor points (:numref:`jitter_solve`). Here, that is the 3B
images of the last 7 scenes. The rig ties the other 13 3B images to the 3N ones.

Similarly, the first 6 3N images are acquired before the first 3B image, so the
rig does not constrain them either. Being reference images, they keep their own
poses, held by the same constraints. The rig ties the other 14 3N images to the
3B ones.

Preparation
~~~~~~~~~~~

Each scene is extracted with ``aster2asp`` (:numref:`aster2asp`), with the scene
id as the output prefix::

  for id in 185016 185025 ... 185304; do
    aster2asp AST_L1A_004*${id}*.hdf -o img/$id
  done

This creates ``img/185016-Band3N.tif``, ``img/185016-Band3N.xml``, etc. See
:numref:`aster` for more on this tool and on inspecting the images.

All images are mapprojected at 15 m onto ``ref_blur.tif``
(:numref:`mapproject`), as in::

  mapproject -t aster     \
    --t_srs EPSG:32611    \
    --tr 15               \
    ref_blur.tif          \
    img/185016-Band3N.tif \
    img/185016-Band3N.xml \
    map/185016-Band3N.tif

The images are bundle-adjusted together, with matches found between the
mapprojected images (:numref:`mapip`), and constraints to keep the triangulated
points near the reference DEM and the cameras near their initial positions::

  bundle_adjust -t aster                    \
    --image-list images.txt                 \
    --camera-list cameras.txt               \
    --mapprojected-data-list mapproj.txt    \
    --auto-overlap-params "ref_blur.tif 15" \
    --ip-per-tile 2000                      \
    --matches-per-tile 1000                 \
    --heights-from-dem ref.tif              \
    --heights-from-dem-uncertainty 50       \
    --camera-position-uncertainty 50,50     \
    --remove-outliers-params '75 3 3 10'    \
    --num-passes 2                          \
    --num-iterations 100                    \
    -o ba/run

The adjusted cameras are saved in the CSM format (:numref:`csm_state`), as
``ba/run-185016-Band3N.adjusted_state.json``, etc.

Stereo and evaluation
~~~~~~~~~~~~~~~~~~~~~

Each scene is processed with stereo with mapprojected images, as in
:numref:`jitter_aster`. Dense matches are saved for the jitter solver
(:numref:`dense_ip`)::

  parallel_stereo -t csm                     \
    --stereo-algorithm asp_mgm               \
    --subpixel-mode 9                        \
    --num-matches-from-disparity 50000       \
    map/185101-Band3N.tif                    \
    map/185101-Band3B.tif                    \
    ba/run-185101-Band3N.adjusted_state.json \
    ba/run-185101-Band3B.adjusted_state.json \
    stereo/185101/run                        \
    ref_blur.tif

The DEMs are created with :ref:`point2dem`::

  point2dem --t_srs EPSG:32611 \
    --tr 30                    \
    --errorimage               \
    stereo/185101/run-PC.tif

The DEMs are mosaicked with ``dem_mosaic`` (:numref:`dem_mosaic`), and compared
with the reference DEM with ``geodiff`` (:numref:`geodiff`). The horizontal
misregistration is measured by correlating the hillshades of the two DEMs
with the correlator mode (:numref:`correlator-mode`), as in :numref:`dem2gcp`.

.. figure:: ../images/aster_rig_ba_hs.png
   :name: aster_rig_ba_hs_fig

   Results after bundle adjustment, for the 20 scenes. Left: the hillshade of
   the reference DEM, over the extent of the ASTER DEM. Middle: the hillshade
   of the ASTER DEM. Right: the triangulation error. Jitter shows up as bands
   across the flight direction in the triangulation error, which has a median
   of 2.2 m.

.. figure:: ../images/aster_rig_ba_diff.png
   :name: aster_rig_ba_diff_fig

   Left and middle: the east-west and north-south ground-plane disparity from
   the hillshade of the ASTER DEM after bundle adjustment to that of the
   reference DEM (:numref:`correlator-mode`), positive to the east and south.
   Right: the ASTER DEM minus the reference DEM, with ``geodiff``
   (:numref:`geodiff`). The disparities have medians of -6.7 m and -3.1 m, and
   NMADs of 13.7 m and 15.8 m, to be compared with the ground sample distance
   of 15 m/pixel. The DEM difference has a median of 1.3 m and an
   NMAD of 5.7 m. Jitter shows up as bands across the flight direction in the
   DEM difference.

Alignment
~~~~~~~~~

The figures above show no notable misregistration. The horizontal offset is
about 7 m, half an image pixel, and the vertical one is about a meter. In
experiments with part of this collection, alignment with ``pc_align``
(:numref:`pc_align`) could not improve on this. Point-to-plane alignment of the
30 m DEMs could not resolve the shift, and alignment from hillshades
(``--initial-transform-from-hillshading``) made it worse. The Nuth and Kaab
method (:numref:`nuth`), which can be accurate to a fraction of a grid cell,
was not tried. Hence alignment was skipped here.

If the offset is larger, the alignment transform must also be applied to the
cameras (:numref:`ba_pc_align`) before solving for jitter, and stereo redone
with the aligned cameras.

If the disparity from the produced DEM to the reference DEM shows a nonlinear
local pattern, which a rigid transform cannot remove, consider using
``dem2gcp`` (:numref:`dem2gcp`) to create GCP. These can then be incorporated
in the jitter solver below (:numref:`jitter_ctx_gcp`).

Shared intrinsics
~~~~~~~~~~~~~~~~~

``aster2asp`` fits a model to each scene separately, so the cameras of the same
sensor end up with slightly different intrinsics. The differences are absorbed
by the orientations, and then a rig cannot fit them.

Hence, before the rig is used, the cameras of each sensor are refit to share
the intrinsics of one reference camera of that sensor, with ``cam_gen``
(:numref:`cam_gen_linescan_intrinsics`). Here the references are the 3N camera
of scene ``185304`` and the 3B camera of scene ``185101``::

  cam_gen --camera-type linescan               \
    img/185016-Band3N.tif                      \
    --input-camera                             \
      ba/run-185016-Band3N.adjusted_state.json \
    --linescan-intrinsics-from                 \
      ba/run-185304-Band3N.adjusted_state.json \
    -o shared/run-185016-Band3N.adjusted_state.json

and the same for the other cameras. The largest change in a pixel ray was 0.06
pixels.

Solving for jitter, without and with the rig
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The jitter solver needs the images and cameras to follow its naming convention
for rigs (:numref:`jitter_rig`). All images of the collection must have the
same group name, followed by the sensor name. Here the images and cameras are
linked as ``in/strip-Band3N-185016.tif``, ``in/strip-Band3N-185016.json``, etc.
The text after the sensor name, the scene id, keeps the names unique. The match
files are renamed in the same way.

The rig configuration (:numref:`rig_config`) lists the two sensors. The
intrinsics in it (focal length, optical center, lens distortion) are
placeholders, as ``jitter_solve`` reads these from each CSM camera, and does not
change them::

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

The orbit constraints (:numref:`jitter_orbit`) hold the cameras of the
collection on one smooth orbit. The orbital group list has all the images. With
the rig, the 3B cameras that follow the 3N ones through the rig are left out of
it automatically. The command is::

  jitter_solve                                \
    --image-list images.txt                   \
    --camera-list cameras.txt                 \
    --match-files-prefix matches/run          \
    --max-pairwise-matches 1000000            \
    --max-initial-reprojection-error 10       \
    --num-iterations 50                       \
    --num-lines-per-position 1000             \
    --num-lines-per-orientation 100           \
    --heights-from-dem ref.tif                \
    --heights-from-dem-uncertainty 50         \
    --anchor-dem ref.tif                      \
    --anchor-dem-uncertainty 50               \
    --num-anchor-points 25000                 \
    --max-anchor-points-to-tri-points-ratio 1 \
    --num-anchor-points-extra-lines 1000      \
    --camera-position-uncertainty 50,50       \
    --orbital-group-list group.txt            \
    --orbit-uncertainty 10,10                 \
    --orbit-along-track-uncertainty 5,5       \
    --orbit-curve-uncertainty 10,10           \
    --orbit-continuity-uncertainty 1          \
    --rig-config rig.txt                      \
    --fix-rig-translations                    \
    -o jitter/run

Without the rig, the last two options are omitted. The matches are the dense
stereo matches of each scene, plus the bundle adjustment matches between
scenes.

The option ``--orbit-continuity-uncertainty`` keeps consecutive 3N cameras in
agreement where they overlap in time. That matters with the rig, as a 3B image
takes its poses from two 3N cameras. Without it, the two 3N cameras differed by
up to 9 m at the same time, and the 3B poses jumped there. With it, the
difference is under 0.2 m.

With the rig, the 3B images not covered in time by the 3N images are solved for
without the rig constraint, with a warning for each. The pose samples of a
camera extend a little past its first and last image lines. These may be
extrapolated from the 3N cameras up to ``--bracket-len`` seconds (0.6 by
default), so that a 3B image whose lines are covered stays on the rig.

Results
~~~~~~~

Stereo is redone with the cameras from each run, for all 20 scenes.

.. figure:: ../images/aster_rig_rig_diff.png
   :name: aster_rig_rig_diff_fig

   Results after jitter correction with the rig. Left and middle: the
   east-west and north-south ground-plane disparity from the hillshade of the
   ASTER DEM to that of the reference DEM, positive to the east and south.
   Right: the ASTER DEM minus the reference DEM. The disparities have medians
   of -7.1 m and -2.5 m, and NMADs of 13.1 m and 15.9 m. The DEM difference has
   a median of 0.4 m and an NMAD of 3.3 m. The bands across the flight
   direction in the DEM difference are mostly gone.

.. figure:: ../images/aster_rig_jitter.png
   :name: aster_rig_jitter_fig

   The effect of the rig, after jitter correction. Left: the ASTER DEM without
   the rig minus the reference DEM. Middle: the same with the rig. Right: the
   ASTER DEM with the rig minus the one without. The two differ in weak bands
   of a couple of meters, much less than the bands before jitter correction
   (:numref:`aster_rig_ba_diff_fig`).

The statistics of the DEM minus the reference DEM, and the median of the
triangulation error, over the 20 scenes, are:

====================  ======  ======  ==========  ==========
Cameras               Median  NMAD    95% of abs  Tri. error
====================  ======  ======  ==========  ==========
Bundle adjustment     1.34 m  5.66 m  13.4 m      2.19 m
Jitter, without rig   0.28 m  3.27 m  10.6 m      0.79 m
Jitter, with rig      0.38 m  3.29 m  10.6 m      0.78 m
====================  ======  ======  ==========  ==========

Jitter correction reduces the bands across the flight direction. The rig result
is close to the one without the rig. The two DEMs differ by an NMAD of 0.56 m,
and the one with the rig is about 0.1 m higher. The horizontal misregistration
is about the same for both.

The rig has fewer free poses, as most 3B cameras follow the 3N ones. Its
result here is not better than without it, but it is more constrained, which may
help where the matches are weak.

The rig constrains only the middle of the collection. At the ends, the first
3N images and the last 3B images are solved for as without the rig. Over the 7
end scenes the DEMs with and without the rig differ by an NMAD of 0.44 m, and
over the 13 middle ones by 0.64 m.
