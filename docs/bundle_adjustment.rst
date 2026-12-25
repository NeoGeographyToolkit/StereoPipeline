.. _bundle_adjustment:

Bundle adjustment
=================

Overview
--------

Errors in satellite position and orientation directly affect the accuracy of
DEMs produced by the Stereo Pipeline. Uncorrected, they cause systematic errors
in the position and slope of the DEM, and can cause severe distortions. With old
mission data, such as Voyager or Apollo, large camera misalignments can also
prevent interest point matching and block automatic search range detection.

.. figure:: images/ba_orig_adjusted.png

   Bundle adjustment is illustrated here using a color-mapped, hill-shaded
   DEM mosaic from Apollo 15, Orbit 33, images. (a) Prior to bundle
   adjustment, large discontinuities can exist between overlapping DEMs
   made from different images. (b) After bundle adjustment, DEM alignment
   errors are minimized and no longer visible.

Bundle adjustment corrects errors in camera position and orientation by
simultaneously adjusting the parameters of many cameras and the 3D locations
of the features they observe. It minimizes the reprojection error, the
discrepancy between where each 3D feature projects into a camera and where it
was measured in the image.

In effect, bundle adjustment makes the observations of a ground feature in
multiple images self-consistent. If they are not consistent, the camera poses
and the 3D feature position are adjusted until they are. This is solved jointly
over many features and images, and works with as few as two overlapping images
or with thousands. The solution is only as good as the data and constraints, so
the result should be checked against reality (:numref:`ba_out_files`).
Geometrically, matching rays from consistent cameras meet at the ground feature
(:numref:`ray_intersect_fig`).

.. figure:: images/rays_intersect.svg
   :name: ray_intersect_fig

   Before bundle adjustment, matching rays from two cameras miss, giving a
   triangulation error (:numref:`triangulation_error`). After adjustment they
   intersect at the feature. Figure adapted from the UW
   `stereopipeline-quickstart
   <https://github.com/uw-cryo/stereopipeline-quickstart>`__ (BSD 3-Clause).

Bundle adjustment can also take advantage of GCPs (:numref:`bagcp`), which are
3D locations of features that are known a priori (often by measuring them by
hand in another existing DEM). GCPs can improve the internal consistency of the
DEM or align it to an existing data product. Finally, even though bundle
adjustment calculates the locations of the 3D objects it views, only the final
properties of the cameras are recorded for use by the Ames Stereo Pipeline.
Those properties can be loaded into the ``parallel_stereo`` program which uses
its own method for triangulating 3D feature locations.

Bundle adjustment is an optional step between image capture and DEM creation,
run before ``parallel_stereo``. It is not required, but it is strongly
recommended for DEMs intended for scientific analysis and publication. It makes
DEMs more internally consistent, and it is the correct way to co-register them
with other data sets and geodetic control networks.

A DEM obtained after bundle adjustment and stereo may need to be aligned
to a known reference coordinate system. For that, use the ``pc_align``
tool (:numref:`pc_align`).

See the options ``--heights-from-dem`` (:numref:`heights_from_dem`)
and ``--reference-terrain`` further down for how to incorporate an
external DEM in bundle adjustment.  Note that these can only locally
refine camera parameters, an initial alignment with ``pc_align`` is
still necessary.

Optimizing camera intrinsics, such as optical center, focal length, and
distortion, is also possible (:numref:`floatingintrinsics`).

.. _baasp:

Running bundle adjustment
-------------------------

Stereo Pipeline provides the ``bundle_adjust`` program
(:numref:`bundle_adjust`).

Start by running ``parallel_stereo`` without using bundle-adjusted camera
models::

    parallel_stereo AS15-M-1134.cub AS15-M-1135.cub run_noadjust/run

See :numref:`nextsteps` for how to improve the quality of stereo
correlation results (at the expense of speed).

Create a DEM and triangulation error image as in :numref:`point2dem`.

Run bundle adjustment::

    bundle_adjust --camera-position-weight 0     \
     --tri-weight 0.1 --tri-robust-threshold 0.1 \
     AS15-M-1134.cub AS15-M-1135.cub -o run_ba/run

Here only camera positions and orientations are refined. How to optimize the
camera intrinsics (if applicable) is discussed further down
(:numref:`floatingintrinsics`).

Run ``parallel_stereo`` while using the bundle-adjusted camera models::

    parallel_stereo AS15-M-1134.cub AS15-M-1135.cub \
      --prev-run-prefix run_noadjust/run            \
      --bundle-adjust-prefix run_ba/run             \
      run_adjust/run 

This should be followed, as before, by creation of a DEM and a triangulation
error image. Note the option ``--prev-run-prefix`` that allowed reusing
the previous run apart from the triangulation step. That speeds up the process,
and works well-enough unless the cameras change a lot.

.. figure:: images/MOC_tri_error.png
   :name: moc_dem_intersection_errors

   An unusually large triangulation error (left), and the version after bundle
   adjustment (right). Note that these do not use the same range of colors. The
   images are produced with the MOC camera (:numref:`moc_example`). The
   remaining wavy pattern is due to jitter, that ASP has a solver for
   (:numref:`jitter_solve`). More illustrations are in
   :numref:`ba_rpc_distortion` and :numref:`ba_frame_linescan_results`.

The wavy jitter pattern above is a per-pose pointing error. Bundle adjustment
cannot remove it, as it applies only one rigid correction per camera. The
``jitter_solve`` tool (:numref:`jitter_solve`) corrects each pose sample
individually (:numref:`ba_vs_jitter_fig`).

Bundle adjustment aims to make the cameras more self-consistent but offers no
guarantees about their absolute positions (unless GCP are used,
:numref:`bagcp`), in fact, the cameras can move away a lot sometimes. The
options ``--tri-weight``, ``--rotation-weight``, and
``--camera-position-weight`` can be used to constrain how much the cameras can
move during bundle adjustment. Note that large values for these may impact the
ability to make the cameras self-consistent.

This program can constrain the triangulated points, and hence the cameras,
relative to a DEM. This option only works when the cameras are already
rather well-aligned to this DEM and only fine-level adjustments are needed.
That is discussed in :numref:`heights_from_dem`.

ASP also offers the tool ``parallel_bundle_adjust`` which can create
match files using multiple processes spread over multiple machines
(:numref:`parallel_bundle_adjust`). These can also be used later
during stereo with the options ``--match-files-prefix`` and
``--clean-match-files-prefix``.

.. _floatingintrinsics:

Floating intrinsics and using a lidar or DEM ground truth
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

This is advanced functionality and rewards careful study.

When the input cameras are of Pinhole type (:numref:`pinholemodels`), optical
bar (:numref:`panoramic`), or CSM (:numref:`csm`), it is possible to optimize
(float, refine) the intrinsic parameters (focal length, optical center,
distortion, with a somewhat different list for optical bar cameras), in addition
to the extrinsics.

It is also possible to take advantage of an existing terrain ground truth, such
as a lidar file or a DEM, to correct imperfectly calibrated intrinsic
parameters, which can result in greatly improved results, such as creating less
distorted DEMs that agree much better with the ground truth.

See :numref:`intrinsics_no_constraints` for how to optimize intrinsics with no
constraints, :numref:`intrinsics_ground_truth` for when ground constraints can
be used (there exist options for sparse ground points and a DEM), and
:numref:`kaguya_ba` for how to have several groups of intrinsics. 

Mixing frame and linescan cameras is discussed in :numref:`ba_frame_linescan`.

.. _intrinsics_no_constraints:

A first attempt at floating the intrinsics
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

This is only an introduction to floating the intrinsics. Detailed examples are
further down.

It is very strongly suggested to ensure that a good number of images exists,
they have a lot of overlap, that the cameras have been already bundle-adjusted
with intrinsics fixed and aligned to a DEM (:numref:`ba_pc_align`). Such a DEM
should be used as a constraint. 

Note that when solving for intrinsics, ``bundle_adjust`` will by default
optimize all intrinsic parameters and will share them across all cameras. This
behavior can be controlled with the ``--intrinsics-to-float`` and
``--intrinsics-to-share`` parameters (:numref:`ba_share_intrinsics`), or in a
finer-grained way, as shown in :numref:`kaguya_ba`.

The first invocation of camera optimization should be with intrinsics fixed::

     bundle_adjust -t nadirpinhole --inline-adjustments      \
       left.tif right.tif left.tsai right.tsai -o run_ba/run

Here two images have been used for illustration purposes, but a larger number
should be used in practice.

It is suggested that one run ``parallel_stereo`` with the obtained cameras::

     parallel_stereo               \
       -t nadirpinhole             \
       --alignment-method epipolar \
       --stereo-algorithm asp_mgm  \
       --subpixel-mode 9           \
       left.tif                    \
       right.tif                   \
       run_ba/run-left.tsai        \
       run_ba/run-right.tsai       \
       run_stereo/run

followed by DEM creation (:numref:`point2dem`)::

     point2dem --tr RESOLUTION --errorimage run_stereo/run-PC.tif

Then examine and plot the intersection error::

     gdalinfo -stats run_stereo/run-IntersectionErr.tif
     colormap run_stereo/run-IntersectionErr.tif
     stereo_gui run_stereo/run-IntersectionErr_CMAP.tif

See :numref:`running-stereo` for other stereo algorithms. For ``colormap``
(:numref:`colormap`), ``--min`` and ``--max`` bounds can be specified if the
automatic range is too large.

It is also suggested to inspect the interest points
(:numref:`stereo_gui_view_ip`)::

     stereo_gui left.tif right.tif run_ba/run

and then viewing the interest points from the menu.

If the interest points are not well-distributed, this may result in large ray
intersection errors where they are missing. Then, one should delete the existing
run directory and create a better set, as discussed in :numref:`custom_ip`.

If the interest points are good and the mean intersection error is
acceptable, but this error shows an odd nonlinear pattern, that means
it may be necessary to optimize the intrinsics. This is done using the
cameras with the optimized extrinsics found earlier. This is just an
early such attempt, better approaches will be suggested below::

     bundle_adjust -t nadirpinhole --inline-adjustments \
       --solve-intrinsics --camera-position-weight 0    \
       --max-pairwise-matches 20000                     \
       left.tif right.tif                               \
       run_ba/run-left.tsai run_ba/run-right.tsai       \
       -o run_ba_intr/run

See :numref:`heights_from_dem` for how to use a DEM as a constraint.
See :numref:`dense_ip` for how to create dense interest points.
Both of these are *very recommended*.

It is important to note that only the non-zero intrinsics will be
optimized, and the step size used in optimizing a certain intrinsic
parameter is proportional to it. Hence, if an intrinsic is 0 and it is
desired to optimize it, it should be set to small non-zero value
suggestive of its final estimated scale. If the algorithm fails to give
a good solution, perhaps different initial values for the intrinsics
should be tried. For example, one can try changing the sign of the
initial distortion coefficients, or make their values much smaller.

It is good to use a lens distortion model such as the one ASP calls
*Tsai* (:numref:`pinholemodels`), as then the distortion operation
is a simple formula, which is fast and convenient in bundle adjustment,
when projecting into the camera is the key operation. Using models
like *Photometrix* and *Brown-Conrady* is not advised.

Here all intrinsics are assumed shared. See
:numref:`kaguya_ba` for how to have several groups of
intrinsics. See also the option ``--intrinsics-to-share``.

Sometimes the camera weight may need to be decreased, even all the way
to 0, if it appears that the solver is not aggressive enough, or it may
need to be increased if perhaps it overfits. This will become less of a
concern if there is some ground truth, as discussed later.

Next, one can run ``parallel_stereo`` as before, with the new cameras, and see
if the obtained solution is more acceptable, that is, if the intersection error
is smaller. It is good to note that a preliminary investigation can already be
made right after bundle adjustment, by looking at the residual error files
before and after bundle adjustment. They are in the ``bundle_adjust`` output
directory, with names::

     initial_residuals_pointmap.csv
     final_residuals_pointmap.csv

If desired, these csv files can be converted to a DEM with
``point2dem``, which can be invoked with::

     --csv-format 1:lon,2:lat,4:height_above_datum

then one can look at their statistics, also have them colorized, and
viewed in ``stereo_gui`` (:numref:`plot_csv`).

This file also shows how often each feature is seen in the images, so,
if three images are present, hopefully many features will be seen three
times.

.. _intrinsics_ground_truth:

Using ground truth when floating the intrinsics
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

If a point cloud having ground truth, such as a DEM or lidar file
exists, say named ``ref.tif``, it can be used as part of bundle
adjustment. For that, the stereo DEM obtained earlier 
needs to be first aligned to this ground truth, such as::

    pc_align --max-displacement VAL           \
      run_stereo/run-DEM.tif ref.tif          \
      --save-inv-transformed-reference-points \
      -o run_align/run 

(see the manual page of this tool in :numref:`pc_align` for more details).

This alignment can then be applied to the cameras as well::

     bundle_adjust                                             \
       -t nadirpinhole                                         \
       --inline-adjustments                                    \
       --initial-transform run_align/run-inverse-transform.txt \
       left.tif                                                \
       right.tif                                               \
       run_ba/run-left.tsai                                    \
       run_ba/run-right.tsai                                   \
       --apply-initial-transform-only                          \
       -o run_align/run

If ``pc_align`` is called with the clouds in reverse order (the denser
cloud should always be the first), when applying the transform to the
cameras in ``bundle_adjust`` one should use ``transform.txt`` instead of
``inverse-transform.txt`` above.

Note that if the ground truth is in CSV format, any tools that use this cloud
must set ``--csv-format`` and perhaps also ``--datum`` and/or ``--csv-srs``.

See :numref:`ba_pc_align` for how to handle the case when input
adjustments exist.

There are two ways of incorporating a ground constraint in bundle adjustment.
The first one assumes that the ground truth is a DEM, and is very easy to use
with a large number of images (:numref:`heights_from_dem`). A second approach
can be used when the ground truth is sparse (and with a DEM as well). This is a
bit more involved (:numref:`reference_terrain`).

.. _heights_from_dem:

Using the heights from a reference DEM
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

In some situations the DEM obtained with ASP is, after alignment, quite similar
to a reference DEM, but the heights may be off. This can happen, for example,
if the focal length or lens distortion are not accurately known. 

In this case it is possible to borrow more accurate information from the
reference DEM. The option for this is ``--heights-from-dem``. An additional
control is given, in the form of the option ``--heights-from-dem-uncertainty``
(1 sigma, in meters). The smaller its value is, the stronger the DEM constraint.
This value divides the difference between the triangulated points being
optimized and their initial value on the DEM when added to the cost function
(:numref:`how_ba_works`). 

The option ``--heights-from-dem-robust-threshold`` ensures that these weighted
differences plateau at a certain level and do not dominate the problem. The
default value is 0.1, which is smaller than the ``--robust-threshold`` value of
0.5, which is used to control the pixel reprojection error, as that is given a
higher priority. It is suggested to not modify this threshold, and adjust
instead ``--heights-from-dem-uncertainty``.

If a triangulated point is not close to the reference DEM, bundle adjustment
falls back to the ``--tri-weight`` constraint.

Here is an example of solving for intrinsics with a DEM constraint. As in the
earlier section, the cameras and the terrain are assumed to be already
aligned::

     bundle_adjust -t nadirpinhole               \
       --inline-adjustments                      \
       --solve-intrinsics                        \
       --intrinsics-to-float all                 \
       --intrinsics-to-share all                 \
       --camera-position-weight 0                \
       --max-pairwise-matches 20000              \
       --heights-from-dem dem.tif                \
       --heights-from-dem-uncertainty 10.0       \
       --parameter-tolerance 1e-12               \
       --remove-outliers-params "75.0 3.0 20 25" \
       left.tif right.tif                        \
       run_align/run-run-left.tsai               \
       run_align/run-run-right.tsai              \
       -o run_ba_hts_from_dem/run

One should be careful with setting ``--heights-from-dem-uncertainty``. Having
it larger will ensure it does not prevent convergence.

The DEM constraint also holds the triangulated points horizontally, where the
input cameras put them, so it resists any GCP (:numref:`ba_gcp_balance`). For
an example with few GCP and a loose DEM constraint see
:numref:`lidar_registration`.

It is *strongly suggested* to use dense interest points (:numref:`dense_ip`), if
solving for intrinsics, and have ``--max-pairwise-matches`` large enough to not
throw some of them out. Here ``--camera-position-weight 0`` is set, as the
DEM constraint is hopefully enough to constrain the solution.

The parameters for removing outliers were set rather generously here, as the
input DEM may not be that accurate. Tying too much to it could otherwise flag
some valid matches as outliers.

The implementation of ``--heights-from-dem`` is as follows. Rays from matching
interest points are intersected with this DEM, and the average of the produced
points is projected vertically onto the DEM. This is declared to be the
intersection point of the rays, and the triangulated points being optimized
are constrained via ``--heights-from-dem-uncertainty`` to be close to this
point. 

It is important to note that this heuristic may not be accurate if the rays have
a large intersection error. But, since bundle adjustment usually has two passes,
at the second pass the improved cameras are used to recompute the point on the
DEM with better accuracy. 

If a resulting DEM exhibits warping and a high quality prior DEM exists, the
:ref:`dem2gcp` program can create GCP for bundle adjustment, to reduce the
warping.

The ``--heights-from-dem`` option can be more effective than using
``--reference-terrain`` when there is a large uncertainty in camera intrinsics.

See two other large-scale examples of using ``--heights-from-dem``, without
floating the intrinsics, in the SkySat processing example (:numref:`skysat`),
using Pinhole cameras, and with linescan Lunar images with variable illumination
(:numref:`sfs-lola`).

Here all intrinsics are assumed shared. See :numref:`kaguya_ba` for how to
have several groups of intrinsics. See also the option
``--intrinsics-to-share``.

It is suggested to look at the documentation of all the options
above and adjust them for the use case at hand.

See :numref:`bundle_adjust` for the documentation of all options
above, and :numref:`ba_out_files` for the output reports being saved,
which can help judge how well the optimization worked.

.. _reference_terrain:

Sparse ground truth and using the disparity
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

This approach works when the ground truth can be sparse, and makes use of the
stereo disparity. It requires more work to set up than the earlier one.

A disparity between the left and right image is created by taking the
disparity obtained in stereo and removing any mapprojection or alignment (option
``--unalign-disparity`` :numref:`triangulation_options`). The same command also
creates dense and uniformly distributed interest point matches
(``--num-matches-from-disp-triplets``), which will be used in bundle adjustment
(:numref:`dense_ip`)::

     stereo_tri -t nadirpinhole               \
       --alignment-method epipolar            \
       --unalign-disparity                    \
       --num-matches-from-disp-triplets 10000 \
       left.tif right.tif                     \
       run_ba/run-left.tsai                   \
       run_ba/run-right.tsai                  \
       run_stereo/run

These options can be added to the original ``parallel_stereo`` command, or, as
shown here, the triangulation stage (``stereo_tri``) can be re-run by itself on
an existing stereo run, reusing the ``run_stereo/run-F.tif`` disparity. The
preferred alignment method should be set above (:numref:`image_alignment`).

The bundle adjustment can be invoked with this disparity, the dense matches, and
the DEM/lidar file. Note that the cameras obtained after alignment are used::

     bundle_adjust -t nadirpinhole                     \
       --inline-adjustments                            \
       --solve-intrinsics                              \
       --camera-position-weight 0                      \
       --max-disp-error 50                             \
       --max-num-reference-points 1000000              \
       --max-pairwise-matches 20000                    \
       --parameter-tolerance 1e-12                     \
       --robust-threshold 2                            \
       --reference-terrain lidar.csv                   \
       --reference-terrain-weight 5                    \
       --disparity-list run_stereo/run-unaligned-D.tif \
       --match-files-prefix run_stereo/run-disp        \
       left.tif right.tif                              \
       run_align/run-run-left.tsai                     \
       run_align/run-run-right.tsai                    \
       -o run_ba_intr_lidar/run

The dense matches created above are saved with the prefix ``run_stereo/run-disp``
(:numref:`dense_ip`), hence the value of ``--match-files-prefix``.

Here the camera position weight is set all the way to 0, since having a
reference terrain is hopefully a sufficient constraint to prevent over-fitting.
The newer option ``--camera-position-uncertainty`` is a suggested control, which
should be set leniently.

Here ``--robust-threshold 2`` is used to make the solver work harder
where the errors are larger. This may be increased somewhat if the
distortion is still not solved well in corners.

See the note earlier in the text about what a good lens distortion
model is.

This tool will write some residual files of the form::

     initial_residuals_reference_terrain.txt
     final_residuals_reference_terrain.txt

which may be studied to see if the error-to-lidar decreased. Each
residual is defined as the distance, in pixels, between a terrain point
projected into the left camera image and then transferred onto the right
image via the unaligned disparity and its direct projection into the
right camera.

If the initial errors in that file are large to start with, say more
than 2-3 pixels, there is a chance something is wrong. Either the
cameras are not well-aligned to each other or to the ground, or the
intrinsics are off too much. In that case it is possible the errors are
too large for this approach to reduce them effectively.

For this process, it is strongly recommended not to rely on bundle adjustment
to create interest points, but to use the dense and uniformly distributed ones
created with stereo (:numref:`dense_ip`).

The hope is that after these directions are followed, this will result
in a smaller intersection error and a smaller error to the lidar/DEM
ground truth (the later can be evaluated by invoking
``geodiff --absolute`` on the ASP-created aligned DEM and the reference
lidar/DEM file).

Here all intrinsics are assumed shared. See
:numref:`kaguya_ba` for how to have several groups of
intrinsics. See also the option ``--intrinsics-to-share``.

When the lidar file is large, in bundle adjustment one can use the flag
``--lon-lat-limit`` to read only a relevant portion of it. This can
speed up setting up the problem but does not affect the optimization.

Sparse ground truth and multiple images
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Everything mentioned earlier works with more than two images, in fact,
having more images is highly desirable, and ideally the images overlap a
lot. For example, one can create stereo pairs consisting of first and
second images, second and third, third and fourth, etc., invoke the
above logic for each pair, that is, run stereo, alignment to the ground
truth, dense interest point generation, creation of unaligned
disparities, and transforming the cameras using the alignment transform
matrix. Then, a directory can be made in which one can copy the dense
interest point files, and run bundle adjustment with intrinsics
optimization jointly for all cameras. Hence, one should use a command as
follows (the example here is for 4 images)::

     disp1=run_stereo12/run-unaligned-D.tif
     disp2=run_stereo23/run-unaligned-D.tif
     disp3=run_stereo34/run-unaligned-D.tif
     bundle_adjust -t nadirpinhole --inline-adjustments \
       --solve-intrinsics --camera-position-weight 0    \
       img1.tif img2.tif img3.tif img4.tif              \
       run_align12/run-img1.tsai                        \
       run_align12/run-img2.tsai                        \
       run_align34/run-img3.tsai                        \
       run_align34/run-img4.tsai                        \
       --reference-terrain lidar.csv                    \
       --disparity-list "$disp1 $disp2 $disp3"          \
       --robust-threshold 2                             \
       --max-disp-error 50                              \
       --max-num-reference-points 1000000               \
       --overlap-limit 1 --parameter-tolerance 1e-12    \
       --reference-terrain-weight 5                     \
       -o run_ba_intr_lidar/run

In case it is desired to omit the disparity between one pair of images,
for example, if they don't overlap, instead of the needed unaligned
disparity one can put the word ``none`` in this list.

Notice that since this joint adjustment was initialized from several
stereo pairs, the second camera picked above, for example, could have
been either the second camera from the first pair, or the first camera
from the second pair, so there was a choice to make. In :numref:`skysat`
an example is shown where a preliminary
bundle adjustment happens at the beginning, without using a reference
terrain, then those cameras are jointly aligned to the reference
terrain, and then one continues as done above, but this time one need
not have dealt with individual stereo pairs.

The option ``--overlap-limit`` can be used to control which images
should be tested for interest point matches, and a good value for it is
say 1 if one plans to use the interest points generated by stereo,
though a value of 2 may not hurt either. One may want to decrease
``--parameter-tolerance``, for example, to 1e-12, and set a value for
``--max-disp-error``, e.g, 50, to exclude unreasonable disparities (this
last number may be something one should experiment with, and the results
can be somewhat sensitive to it). A larger value of
``--reference-terrain-weight`` can improve the alignment of the cameras
to the reference terrain.

Also note the earlier comment about sharing and floating the intrinsics
individually.

.. _kaguya_ba:

Refining the intrinsics per sensor
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Given a set of sensors, with each acquiring several images, the intrinsics are
optimized per sensor. All images acquired with the same sensor will share the
same intrinsics, and none will be shared across sensors. To keep some
intrinsics separate for each camera, see :numref:`ba_share_intrinsics`.

This example uses Kaguya TC linescan cameras and the CSM camera model
(:numref:`csm`). Pinhole cameras in .tsai format (:numref:`pinholemodels`) and
Frame cameras in CSM format (:numref:`csm_frame_def`) can be used as well.

See :numref:`floatingintrinsics` for an introduction on how optimizing intrinsics
works, and :numref:`kaguya_tc` for how to prepare and use Kaguya TC cameras.

See :numref:`ba_frame_linescan` for fine-level control per group and for how 
to mix frame and linescan cameras.

.. _kaguya_watch:

Things to watch for
^^^^^^^^^^^^^^^^^^^

Optimizing the intrinsics can be tricky. One has to be careful to select a
non-small set of images that have a lot of overlap, similar illumination, and 
an overall good baseline between enough images (:numref:`stereo_pairs`).

It is suggested to do a lot of inspections along the way. If things turn out to
work poorly, it is often hard to understand at what step the process failed.
Most of the time the fault lies with the data not satisfying the assumptions
being made.

The process will fail if, for example, the data is not well-aligned before
the refinement of intrinsics is started, if the illumination is so different that
interest point matches cannot be found, or if something changed about a sensor
and the same intrinsics don't work for all images acquired with that sensor.

The ``cam_test`` tool (:numref:`cam_test`) can be used to check if the distortion
model gets inverted correctly. The distortion model should also be expressive
enough to model the distortion in the images.

Image selection
^^^^^^^^^^^^^^^

A set of 10 Kaguya stereo pairs with a lot of overlap was chosen (20 images in
total). The left image was acquired with the ``TC1`` sensor, and the right one
with ``TC2``. These sensors have different intrinsics.

Some Kaguya images have different widths. These should not be mixed together.
Of the images with narrower width, it was observed that images acquired with 
"morning" illumination need different calibration than the rest. Hence,
there will be two groups of intrinsics for the narrow TC images.

Some images had very large difference in illumination (not for the same stereo
pair). Then, finding of matching interest points can fail. Kaguya images are
rather well-registered to start with, so the resulting small misalignment that
could not be corrected by bundle adjustment was not a problem in solving for
intrinsics, and ``pc_align`` (:numref:`pc_align`) was used later for individual
alignment. This is not preferable, in general. It was tricky however to find
many images with a lot of overlap, so this had to make do.

A modification of the work flow for the case of images with very different
illumination is in :numref:`kaguya_ba_illumination`.

.. _kaguya_ba_initial_ba:

Initial bundle adjustment with fixed intrinsics
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Put the image and camera names in plain text files named ``images.txt`` and
``cameras.txt``. These must be in one-to-one correspondence, and with one image
or camera per line. 

The order should be with TC1 images being before TC2. Later the same order is
used when these are subdivided by sensor.

Initial bundle adjustment is done with the intrinsics fixed.

::

     parallel_bundle_adjust                      \
       --nodes-list nodes.txt                    \
       --image-list images.txt                   \
       --camera-list cameras.txt                 \
       --num-iterations 50                       \
       --tri-weight 0.2                          \
       --tri-robust-threshold 0.2                \
       --camera-position-weight 0                \
       --auto-overlap-params 'dem.tif 15'        \
       --remove-outliers-params '75.0 3.0 20 20' \
       --ip-per-tile 2000                        \
       --matches-per-tile 2000                   \
       --max-pairwise-matches 20000              \
       -o ba/run 

The option ``--auto-overlap-params`` is used with a prior DEM (such as gridded
and filled with ``point2dem`` at low resolution based on LOLA RDR data). This is
needed to estimate which image pairs overlap.

The option ``--remove-outliers-params`` is set so that only the worst outliers
(with reprojection error of 20 pixels or more) are removed. That because
imperfect intrinsics may result in accurate interest points that have a
somewhat large reprojection error. Such features in the corners should be kept,
to help refine the distortion parameters.

The option ``--ip-per-tile`` is set to a large value so that many interest
points are generated, and then the best ones are kept. This can be way too large
for big images. (Consider using instead ``--ip-per-image``.) The option
``--matches-per-tile`` tries to ensure matches are uniformly distributed
(:numref:`custom_ip`).

Normally 50 iterations should be enough. Two passes will happen. After each 
pass outliers will be removed.

It is very strongly suggested to inspect the obtained clean match files (that
is, without outliers) with ``stereo_gui``
(:numref:`stereo_gui_pairwise_matches`), and reprojection errors in the final
``pointmap.csv`` file (:numref:`ba_out_files`), using ``stereo_gui`` as well
(:numref:`plot_csv`). Insufficient or poorly distributed clean interest point
matches will result in a poor solution.

The reprojection errors are plotted in :numref:`kaguya_intrinsics_opt_example`.

Running stereo
^^^^^^^^^^^^^^

The optimized CSM cameras saved in the ``ba`` directory are used
(:numref:`csm_state`). For each stereo pair, run::

    parallel_stereo                    \
      --job-size-h 2500                \
      --job-size-w 2500                \
      --stereo-algorithm asp_mgm       \
      --subpixel-mode 9                \
      --nodes-list nodes.txt           \
      left.cub right.cub               \
      ba/run-left.adjusted_state.json  \
      ba/run-right.adjusted_state.json \
      stereo_left_right/run

Then a DEM is created at the resolution of the input images,
which in this case is 10 m/pixel. The local stereographic projection
will be used.

::

    point2dem --tr 10    \
      --errorimage       \
      --stereographic    \
      --proj-lon 93.7608 \
      --proj-lat 3.6282  \
      stereo_left_right/run-PC.tif

Normally it is suggested to rerun stereo with mapprojected images
(:numref:`mapproj-example`) to get higher quality results. For the current goal,
of optimizing the intrinsics, the produced terrain is good enough. See also
:numref:`nextsteps` for a discussion of various stereo algorithms.

Inspect the produced DEMs and intersection error files (:numref:`point2dem`).
The latter can be colorized (:numref:`colorize`). Use ``gdalinfo -stats``
(:numref:`gdal_tools`) to see the statistics of the intersection error. In this
case it turns out to be around 4 m, which, given the ground resolution of 10
m/pixel, is on the high side. The intersection errors are also higher at left
and right image edges, due to distortion. (For a frame sensor this error will
instead be larger in the corners.)

Evaluating agreement between the DEMs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Overlay the produced DEMs and check for any misalignment. This may happen 
if there are insufficient interest points or if the unmodeled distortion 
is large.

Create a blended average DEM from the produced DEMs using the
``dem_mosaic`` (:numref:`dem_mosaic`)::

     dem_mosaic stereo*/run-DEM.tif -o mosaic_ba.tif

Alternatively, such a DEM can be created from LOLA RDR data
(:numref:`csv_format`), if dense enough, as::

  point2dem                               \
    --csv-format 2:lon,3:lat,4:radius_km  \
    --search-radius-factor 10             \
    --tr <grid size> --t_srs <projection> \
    lola.csv

It is likely better, however, to ensure there is a lot of overlap between the
input images and use the stereo DEM mosaic rather than LOLA.

*The process will fail if the DEM that is used as a constraint is misaligned
with the cameras.* Alignment is discussed in :numref:`intrinsics_ground_truth`.
 
It is useful to subtract each DEM from the mosaic using ``geodiff``
(:numref:`geodiff`)::

     geodiff mosaic_ba.tif stereo_left_right/run-DEM.tif \
       -o stereo_left_right/run

These differences can be colorized with ``stereo_gui`` using the ``--colorbar``
option (:numref:`colorize`). The std dev of the obtained signed difference 
can be used as a measure of discrepancy. These errors should go down after
refining the intrinsics.

Uniformly distributed interest points
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

For the next step, refining the intrinsics, it is important to have
well-distributed interest points. 

Normally, the sparse interest points produced with bundle adjustment so far can
be used. *For most precise work, dense and uniformly distributed interest points
produced from disparity are necessary* (:numref:`dense_ip`).

For example, if the input dataset consists of 6 overlapping stereo pairs, stereo
can be run between each left image and every other right image, producing 36
sets of dense interest points. See an example in :numref:`change3`.

The interest point file names must be changed to respect the *naming convention*
(:numref:`ba_match_files`), reflecting the names of the raw images, then passed
to ``bundle_adjust`` via the ``--match-files`` option.

One can also take the sparse interest points, and augment them with dense
interest points from stereo only for a select set of pairs. All these must
then use the same naming convention.

Refining the intrinsics
^^^^^^^^^^^^^^^^^^^^^^^

The camera files produced earlier by ``bundle_adjust``, with names as
``ba/run-*.adjusted_state.json``, are used here. These have the refined position
and orientation. They are re-optimized together with the intrinsics parameters,
including distortion (which in ``bundle_adjust`` goes by the name
``other_intrinsics``).

The images and (adjusted) cameras for individual sensors should be put in
separate files, but in the same overall order as before, to be able reuse the
match files. Then, the image lists will be passed to the ``--image-list`` option
with comma as separator (no spaces), and the same for the camera lists. The
bundle adjustment command becomes::

  bundle_adjust --solve-intrinsics                 \
    --inline-adjustments                           \
    --intrinsics-to-float                          \
    "optical_center focal_length other_intrinsics" \
    --image-list tc1_images.txt,tc2_images.txt     \
    --camera-list tc1_cameras.txt,tc2_cameras.txt  \
    --num-iterations 10                            \
    --clean-match-files-prefix ba/run              \
    --heights-from-dem mosaic_ba.tif               \
    --heights-from-dem-uncertainty 10.0            \
    --heights-from-dem-robust-threshold 0.1        \
    --remove-outliers-params '75.0 3.0 20 20'      \
    --max-pairwise-matches 20000                   \
    -o ba_other_intrinsics/run

See :numref:`heights_from_dem` for the option ``--heights-from-dem``, and 
:numref:`bundle_adjust` for the documentation of all options above.

If only a single sensor exists, the option ``--intrinsics-to-share`` should be
set.

If large errors are still left at the image periphery, adjust
``--heights-from-dem-uncertainty``. If a small value of this is used with an
inaccurate prior DEM, it will make the results worse. Also consider adding more
images overlapping with the current ones.

Some lens distortion parameters can be kept fixed (option
``--fixed-distortion-indices``).

.. figure:: images/kaguya_intrinsics_opt_example.jpg
   :name: kaguya_intrinsics_opt_example
   :alt: kaguya_intrinsics_opt_example

   The reprojection errors (``pointmap.csv``) before (top) and after (bottom)
   refinement of distortion. Some outliers are still visible but are harmless.
   Dense and uniformly distributed interest points (:numref:`dense_ip`) are
   strongly suggested, but not used here. 
   
   It can be seen that many red vertical patterns are now much attenuated (these
   correspond to individual image edges). On the right some systematic errors
   are seen (due to the search range in stereo chosen here being too small and
   some ridges having been missed). Those do not affect the optimization. Using
   mapprojected images would have helped with this. The ultimate check will be
   the comparison with LOLA RDR (:numref:`kaguya_intrinsics_alignment_diff`).
   Plotted with ``stereo_gui`` (:numref:`plot_csv`).

Recreation of the stereo DEMs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The new cameras can be used to redo stereo and the DEMs. It is suggested to 
use the option ``--prev-run-prefix`` in ``parallel_stereo`` to 
redo only the triangulation operation, which greatly speeds up processing
(see :numref:`bathy_reuse_run` and :numref:`mapproj_reuse`).

As before, it is suggested to examine the intersection error and the difference
between each produced DEM and the corresponding combined averaged DEM. These
errors drop by a factor of about 2 and 1.5 respectively. 

Comparing to an external ground truth
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Here the intrinsics were solved for by constraining against the averaged
mosaicked DEM of the stereo pairs produced with initial intrinsics. This works
reasonably well if the error due to distortion is somewhat small and the stereo
pairs overlap enough that this error gets averaged out in the mosaic.

Ideally, a known accurate external DEM should be used. For example, one could
create DEMs using LRO NAC data. Note that many such DEMs would be need to be
combined, because LRO NAC has a much smaller footprint.

Should such a DEM exist, before using it instead of the averaged mosaic, the
mosaic (or individual stereo DEMs) should be first aligned to the external DEM.
Then, the same alignment transform should be applied to the cameras
(:numref:`ba_pc_align`). Then the intrinsics optimization can happen as before. 

The sparse `LOLA RDR
<https://ode.rsl.wustl.edu/moon/tools?displaypage=lolardr>`_ dataset
(:numref:`csv_format`) is used for final validation. This works well enough
because the ground footprint of Kaguya TC is rather large.

Each stereo DEM, before and after intrinsics refinement, is individually aligned to 
LOLA, and the signed difference to LOLA is found.

::

     pc_align --max-displacement 50                  \
       --save-inv-transformed-reference-points       \
       dem.tif lola.csv                              \
       -o run_align/run

     point2dem --tr 10   \
      --errorimage       \
      --stereographic    \
      --proj-lon 93.7608 \
      --proj-lat 3.6282  \
      run_align/run-trans_reference.tif 

    geodiff --csv-format 2:lon,3:lat,4:radius_km     \
      run_align/run-trans_reference-DEM.tif lola.csv \
      -o run_align/run

The ``pc_align`` tool is quite sensitive to the value of ``--max-displacement``
(:numref:`pc_align_max_displacement`). Here it was chosen to be somewhat larger
than the vertical difference between the two datasets to align. That because
KaguyaTC is already reasonably well-aligned.

.. figure:: images/kaguya_intrinsics_diff.png
   :name: kaguya_intrinsics_alignment_diff
   :alt: kaguya_intrinsics_alignment_diff

   The signed difference between aligned stereo DEMs and LOLA RDR before (top)
   and after (bottom) refinement of distortion. (Blue = -20 meters, red = 20
   meters.) It can be seen that the warping of the DEMs due to distortion is much
   reduced. Plotted with ``stereo_gui`` (:numref:`plot_csv`).

.. _kaguya_ba_illumination:

Handling images with very different illumination
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

If each stereo pair has consistent illumination, but the illumination is very
different between pairs, then the above approach may not work well as tie points
could be hard to find. It is suggested to do the initial bundle adjustment per
each stereo pair, followed by alignment of the individual produced DEMs to a
reference dataset.

Apply the alignment transform to the pairwise bundle-adjusted cameras as well
(:numref:`ba_pc_align`), and use these cameras for the refinement of intrinsics,
with the ground constraint being the mosaic of these aligned DEMs. 

It is suggested to examine how each aligned DEM differs from the
reference, and the same for their mosaic. The hope is that the mosaicking will
average out the errors in the individual DEMs.

If a lot of such stereo pairs are present, for the purpose of refinement of
intrinsics it is suggested to pick just a handful of them, corresponding to the
area where the mosaicked DEM differs least from the reference, so where the
distortion artifacts are most likely to have been averaged well.

.. _ba_share_intrinsics:

Controlling which intrinsics are shared
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The intrinsics are the focal length, the optical center, and the other
intrinsics (lens distortion, or for optical bar cameras the remaining model
parameters). Each can be shared by a group of cameras, so that one value is
solved for the group, or kept separate for each camera.

By default, with a single list of images, all intrinsics are shared by all
cameras. With an image list per sensor (:numref:`kaguya_ba`), all intrinsics
are shared by the cameras of each sensor, and none are shared across sensors.

The option ``--intrinsics-to-share`` changes this. The intrinsics listed there
are shared, and the rest are kept separate for each camera. With a single list,
the listed ones are shared by all cameras. With a list per sensor, they are
shared within each sensor.

For example, the images of one sensor may have been cropped differently, so
the optical center is at a different pixel in each, while the optics are the
same. Then use::

    --intrinsics-to-share 'focal_length other_intrinsics'

so that each image keeps its own optical center, while the focal length and
distortion are solved once per sensor.

Which intrinsics are shared is separate from which are optimized, which is set
with ``--intrinsics-to-float``. An intrinsic that is held fixed can still be
shared or not.

The other intrinsics are shared or kept separate together, as one block. For
optical bar cameras, see :numref:`kh9_controls` for the velocity, which can be
shared by all cameras with a single list.

The cameras in a group must start with the same values for the intrinsics they
share. Otherwise ``bundle_adjust`` stops with an error (as of build 2026/12,
:numref:`release`). This can be overridden with ``--copy-shared-intrinsics``.

.. _ba_frame_linescan:

Mixing frame and linescan cameras
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

So far the discussion covered refining the intrinsics for pinhole (frame)
cameras, such as in :numref:`heights_from_dem`, and for linescan cameras, such
as in :numref:`kaguya_ba`.

Here the situation when both are present is considered. It is assumed that the
images acquired with these sensors are close in time and have similar
illumination. There should be a solid amount of image overlap, especially in the
corners of the images whose distortion should be optimized. 

It will be illustrated how the presumably more accurate linescan sensor images
can be used to refine the intrinsics of the frame sensor.

Preparing the inputs
^^^^^^^^^^^^^^^^^^^^

The frame cameras can be in the black-box RPC format (:numref:`rpc`), or any
other format supported by ASP. The cameras can be converted to the CSM format
using ``cam_gen`` (:numref:`cam_gen_frame`). This will find the best-fit
intrinsics, including the lens distortion. 

It is important to know at least the focal length of the frame cameras somewhat
accurately. This can be inferred based on satellite elevation and ground
footprint.

Once the first frame camera is converted to CSM, the rest of them that are
supposed to be for the same sensor model can borrow the just-solved intrinsic
parameters using the option ``--sample-file prev_file.json`` (the ``cam_gen``
manual has the full invocation).

The linescan cameras can be converted to CSM format using ``cam_gen`` as well
(:numref:`cam_gen_linescan`). This does not find a best-fit model, but rather
reads the linescan sensor poses and intrinsics from the input file.  

This basic example assumes two frame camera images sharing intrinsics, named
``frame1.tif`` and ``frame2.tif``, and two linescan camera images, whose
intrinsics are not enforced to be shared. They
can even be from different vendors. The linescan intrinsics will be kept fixed.
Assume these files are named ``ls1.tif`` and ``ls2.tif``. The camera
names will have the same convention, but ending in ``.json``.

Initial bundle adjustment
^^^^^^^^^^^^^^^^^^^^^^^^^

The same approach as in :numref:`kaguya_ba_initial_ba` can be used.
A DEM may be helpful to help figure out which image pairs overlap, but is not 
strictly necessary. 

Ensure consistent order of the images and cameras, both here and in the next
steps. This will guarantee that all generated match files will be used. The
order here will be ``frame1``, ``frame2``, ``ls1``, ``ls2``.

It is very strongly suggested to examine the stereo convergence angles
(:numref:`ba_conv_angle`). At least some of them should be at least 10-15
degrees, to ensure a robust solution.

Also examine the pairwise matches in ``stereo_gui``
(:numref:`stereo_gui_pairwise_matches`), the final residuals per camera
(:numref:`ba_errors_per_camera`), and per triangulated point
(:numref:`ba_err_per_point`). The latter can be visualized in ``stereo_gui``
(:numref:`plot_csv`). The goal is to ensure well-distributed features,
and that the errors are pushed down uniformly.

Dense interest points produced from stereo are strongly suggested
(:numref:`dense_ip`). An example using these is in :numref:`change3`.

Evaluation of terrain models
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

As in :numref:`kaguya_ba`, it is suggested to create several stereo DEMs after
the initial bundle adjustment. For example, make one DEM for the frame camera
pair, and a second for the linescan one. Use mapprojected images, the
``asp_mgm`` algorithm (:numref:`nextsteps`), and a local stereographic
projection for the produced DEMs.

One should examine the triangulation error for each DEM
(:numref:`triangulation_error`), and the difference between them with
``geodiff`` (:numref:`geodiff`). Strong systematic errors for the frame camera
data will then motivate the next steps.

Refinement of the frame camera intrinsics
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The recipe in :numref:`kaguya_ba` is followed closely. For the refinement step,
it is suggested to use the linescan DEM as a constraint (option
``--heights-from-dem``). If a different DEM is employed, the produced bundle-adjusted
cameras and DEMs should be aligned to it first (:numref:`ba_pc_align`).

As in :numref:`kaguya_ba`, several text files need to be created, each having
the names of the images whose intrinsics are shared, and the same for the
cameras.

If it is not certain that the linescan cameras have the same intrinsics, they
can be kept in different files. Those intrinsics are kept fixed in either case.

Assume the previous bundle adjustment was done with the output prefix
``ba/run``. The files for the next step are created as follows. For the
cameras::

    ls ba/run-frame1.adjusted_state.json \
       ba/run-frame2.adjusted_state.json > frame_cameras.txt
    ls ba/run-ls1.adjusted_state.json > ls1_cameras.txt
    ls ba/run-ls2.adjusted_state.json > ls2_cameras.txt
 
and similarly the images. Hence, there are 3 groups of sensors. These
files will be passed to ``bundle_adjust`` as follows::

  --image-list frame_images.txt,ls1_images.txt,ls2_images.txt \
  --camera-list frame_cameras.txt,ls1_cameras.txt,ls2_cameras.txt
 
Use a comma as separator, and no spaces.

The intrinsics for the frame cameras are floated, and the linescan intrinsics
(but not poses) are kept fixed. This is accomplished with the option::

    --intrinsics-to-float \
      '1:focal_length,optical_center,other_intrinsics 2:none 3:none'

Optimizing the optical center may not be necessary, as this intrinsic parameter
may correlate with the position of the cameras, and these are not easy to
separate. Optimizing this may produce an implausible optical center.

Dense matches from disparity are strongly recommended (:numref:`dense_ip`).

Some lens distortion parameters can be kept fixed (option
``--fixed-distortion-indices``).

.. _ba_frame_linescan_results:

Post-refinement evaluation
^^^^^^^^^^^^^^^^^^^^^^^^^^

New DEMs and intersection error maps can be created. The previous stereo runs
can be reused with the option ``--prev-run-prefix`` in ``parallel_stereo`` (:numref:`mapproj_reuse`).

.. figure:: images/frame_linescan_dem_diff.png
   :name: frame_linescan_dem_diff
   :alt: frame_linescan_dem_diff

   The signed difference between the frame and linescan DEMs before intrinsics
   refinement (left) and after (right).

.. figure:: images/frame_linescan_intersection_error.png
   :name: frame_linescan_intersection_error
   :alt: frame_linescan_intersection_error

   The triangulation error for the frame cameras before refinement of intrinsics
   (left) and after (right). It can be seen in both figures that systematic
   differences are greatly reduced.

.. _custom_ip:

Custom approaches to interest points
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. _sparse_ip:

Sparse and roughly uniformly distributed interest points
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

To attempt to create roughly uniformly distributed *sparse* interest points
during bundle adjustment, use options along the lines ``--ip-per-tile 1000
--matches-per-tile 500 --max-pairwise-matches 10000``.  

If the images have very different perspectives, it is suggested to create the
interest points based on mapprojected images (:numref:`mapip`).

Note that if the images are big, this will result in a very large number of
potential matches, because a tile has the size of 1024 pixels. (See
:numref:`ba_options` for the reference documentation for these options.)

To produce sparse interest point matches that are accurate to *subpixel level*,
use ``--ip-detect-method 1``.

.. _dense_ip:

Dense and uniformly distributed interest points
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Dense and uniformly distributed interest points can be created during stereo
(:numref:`tutorial`). If having many images, that will mean many combinations of
stereo pairs. A representative set of stereo pairs between all images is usually
sufficient.

The resulting interest points will be between the *original, unprojected and
unaligned images*. This is true even when stereo itself is done with
mapprojected images.

For each stereo invocation, add options along the lines of::

    --num-matches-from-disparity 10000

or::

    --num-matches-from-disp-triplets 10000

in order to create such a match file. 

The latter option will ensure that, when there are more than two images, a dense
subset of features within area of overlap will have corresponding matches in
more than two images, with a single triangulated point on the ground for each
such matching feature set. If having many such stereo pairs, some triangulated
points will be represented with matches in all images.

This can be quite important for bundle adjustment. This number of features for
each triangulated point is the last field in the ``pointmap.csv`` report files
(:numref:`ba_err_per_point`). 

In the latest ASP (:numref:`release`), these options are equivalent.

The produced match file name is named along the lines of::

   run/run-disp-left__right.match

where ``left.tif`` and ``right.tif`` are the input images. If these images are
mapprojected, the latest ASP (post version 3.4.0) will instead adjust the match
file name to reflect the original, unprojected image names, as the matches are
between those images.

This does not apply in ``--correlator-mode`` (:numref:`correlator-mode`). Then
there are no cameras, so the dense matches cannot be un-projected to the original
images.

In either case, the produced match files must be copied from individual stereo
runs to the same directory, and *use the standard naming convention* for the
original image names (:numref:`ba_match_files`). The match files must be passed
to ``bundle_adjust`` via the ``--match-files-prefix`` option. In this example,
the prefix would be ``run/run-disp``.

Invoke ``bundle_adjust`` a value of ``--max-pairwise-matches`` that is *at least
twice* the number of matches created here to ensure they are all kept.

A detailed example of using dense matches for bundle adjustment is in
:numref:`change3`.

These options are formally described in :numref:`triangulation_options`. 

.. _mapip:

Creating interest point matches using mapprojected images
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

To make it easier to create interest point matches in situations when the images
are very different or taken from very diverse perspectives, the images can be
first mapprojected onto a DEM, as then they look a lot more similar. The
interest points are created among the mapprojected images, and the matches are
transferred to the original images.

This can produce many more interest points when the difference of perspective or
scale between images is large. This is done with automatic or manual (GUI) means,
as described below.

Given three images ``A.tif``, ``B.tif``, and ``C.tif``,
cameras ``A.tsai``, ``B.tsai``, and ``C.tsai``, and a DEM named ``dem.tif``,
mapproject the images onto this DEM (:numref:`mapproject`), obtaining the images
``A.map.tif``, ``B.map.tif``, and ``C.map.tif``.

::

    for f in A B C; do
        mapproject --tr 1.0 dem.tif $f.tif $f.tsai $f.map.tif
    done

The same resolution (option ``--tr``) should be used for all images, which should
be a compromise between the ground sample distance values for these images.

See :numref:`mapproj-example` how to find a DEM for mapprojection and other
details.

Automatic matching
""""""""""""""""""

Bundle adjustment will find interest point matches among the mapprojected images,
and transfer them to the original images. Run::

    bundle_adjust A.tif B.tif C.tif A.tsai B.tsai C.tsai          \
      --mapprojected-data 'A.map.tif B.map.tif C.map.tif dem.tif' \
      --min-matches 0 -o run/run

This will not recreate any existing match files either for
mapprojected images or for unprojected ones. If that is
desired, existing match files need to be deleted first.

Add options such as ``--ip-per-tile 250 --matches-per-tile 250`` if needed to
increase the number of interest point matches.

If these images become too many to set on the command line, use the
options ``--image-list``, ``--camera-list``, ``--mapprojected-data-list``
(:numref:`ba_options`).

The DEM at the end of this option is optional in the latest builds,
if it can be looked up from the geoheader of the mapprojected images.

Each mapprojected image stores in its metadata the name of the original
image, the camera model, the bundle-adjust prefix, if any, and the DEM it
was mapprojected onto. Hence, the above command will succeed even if invoked
with different cameras than the ones used for mapprojection, as long as the
original cameras are still present and did not change.

If the mapprojected images are still too different for interest point
matching among them to succeed, one can try to bring in more images that
are intermediate in appearance or illumination between the existing
ones, so bridging the gap.

It is suggested to use ``--mapprojected-data`` with ``--auto-overlap-params.``
Then, the interest point matching will be restricted to the region of overlap
(expanded by the percentage in the latter option).

Adding ``--matches-as-txt`` (:numref:`txt_match`) makes both the match file among
the mapprojected images and the unprojected camera-level match file be read and
written in plain text. Externally computed matches among the mapprojected images
can be provided this way, as long as ``--mapprojected-data`` is set, so they get
unprojected to the cameras. Such a match file should follow the naming
convention (:numref:`ba_match_files`). See :numref:`txt_map_match` for more
details.

Manual matching in the GUI
""""""""""""""""""""""""""

Alternatively, interest point matching can be done *manually* in the GUI as
follows::

     stereo_gui --view-matches A.map.tif B.map.tif C.map.tif run/run

Interest points can be picked by right-clicking on the same feature in each
image, from left to right, and selecting ``Add match point``. Repeat this
process for a different feature. The matches can be saved to disk from the menu.

The bundle adjustment command from above can be invoked to unproject the
matches. Do not forget to first delete first the match files among unprojected
images so that ``bundle_adjust`` can recreate them based on the projected
images.

Run::

     stereo_gui --view-matches A.tif B.tif C.tif run/run

to check if the interest point matches, that were created using mapprojected
images, were correctly transferred to the original images. Consider using instead
the option ``--pairwise-matches`` if some features are not seen in all images.

See :numref:`sfs3` for an illustration of this process.

.. figure:: images/sfs3.jpg
   :name: sfs3
   :alt: interest points picked manually

   An illustration of how interest points are picked manually for the
   purpose of bundle adjustment. This is normally not necessary
   if there exist images with intermediate illumination.

.. _limit_ip:

Limit extent of interest point matches
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

To limit the triangulated points produced from interest points to a certain area
during bundle adjustment, two approaches are supported. One is the option
``--proj-win``, coupled with ``--proj-str``. 

The other is using the ``--weight-image`` option (also supported by the jitter
solver, :numref:`jitter_solve`). In locations where a given georeferenced weight
image has non-positive or nodata values, triangulated points will be ignored.
Otherwise each pixel reprojection error will be multiplied by the weight closest
geographically to the triangulated point. The effect is to work harder on the
areas where the weight is higher. 
 
Such a weight image can be created from a regular georeferenced image with
positive pixel values as follows. Open it in ``stereo_gui``, and draw on top of
it one or more polygons, each being traversed in a counterclockwise direction,
and with any holes oriented clockwise (:numref:`plot_poly`). Save this shape as
``poly.shp``, and then run::

    cp georeferenced_image.tif aux_image.tif
    gdal_rasterize -i -burn -32768 poly.shp aux_image.tif

This will keep the data inside the polygons and set the data outside to this value.
The value to burn should be negative and smaller than any valid pixel value in
the image. To keep the data outside the polygons, omit the ``-i`` option.

Then, create a mask of valid values using ``image_calc`` (:numref:`image_calc`),
as follows::

    image_calc -c "max(sign(var_0), 0)" \
     --output-nodata-value var_0        \
     aux_image.tif -o weight.tif

Examine the obtained image in ``stereo_gui`` and click on various pixels to
inspect the values. 

If the image does not have positive values to start with, those values
can be first shifted up with ``image_calc``. 

Various such weight images can be merged with ``dem_mosaic``
(:numref:`dem_mosaic`) or the values manipulated with ``image_calc``.

.. _ba_rpc_distortion:

RPC lens distortion
~~~~~~~~~~~~~~~~~~~

ASP provides a lens distortion model for Pinhole cameras
(:numref:`pinholemodels`) that uses Rational Polynomial Coefficients (RPC) of
arbitrary degree (:numref:`rpc_distortion`). This can help fit lens distortion
where other simpler models cannot.

The tool ``convert_pinhole_model`` (:numref:`convert_pinhole_model`) can create
camera models with RPC distortion. 

As of build 2026/11 (:numref:`release`), the distortion coefficients are
optimized directly from their initial values, including when they start at zero,
so no manual modification is needed. In older builds they had to be set to about
1e-7 or more, as otherwise they would be hard to optimize and stay small. If the
solver does not adequately optimize a distortion parameter, a small initial value
can be set with ``--min-distortion``.

See :numref:`intrinsics_ground_truth` and :numref:`kaguya_ba` for examples of
how to to optimize the lens distortion. An example specifically using RPC is
illustrated in :numref:`kh7_fig`. It is suggested to use dense interest point
matches from disparity (:numref:`dense_ip`).

.. figure:: images/biradial_err_rpc.png

  Triangulation error (:numref:`triangulation_error`) examples without modeling
  distortion (top), and after optimizing the lens distortion with RPC of degree
  6 (bottom). The dataset for this example was acquired by a drone and had "biradial"
  distortion.
  
.. _jigsaw:

Bundle adjustment using ISIS
----------------------------

What follows describes how to do bundle adjustment using ISIS's
toolchain. It also serves to describe bundle adjustment in more detail,
which is applicable to other bundle adjustment tools as well, including
Stereo Pipeline's own tool.

ASP's ``bundle_adjust`` program can read and write the ISIS control network
format, hence the ASP and ISIS tools can be compared or used together
(:numref:`control_network`).

In bundle adjustment, the position and orientation of each camera
station are determined jointly with the 3D position of a set of image
tie-points points chosen in the overlapping regions between images. Tie
points, as suggested by the name, tie multiple camera images together.
Their physical manifestation would be a rock or small crater than can be
observed across more than one image.

Tie-points are automatically extracted using ISIS's ``autoseed`` and
``pointreg`` (alternatively one could use a number of outside methods
such as the famous SURF :cite:`surf08`). Creating a
collection of tie points, called a *control network*, is a three step
process. First, a general geographic layout of the points must be
decided upon. This is traditionally just a grid layout that has some
spacing that allows for about 20-30 measurements to be made per image.
This shows up in slightly different projected locations in each image
due to their slight misalignments. The second step is to have an
automatic registration algorithm try to find the same feature in all
images using the prior grid as a starting location. The third step is to
manually verify all measurements visually, checking to ensure that each
measurement is looking at the same feature.

.. figure:: images/ba_feature_observation.png
   :name: ba_feature
   :alt:  A feature observation

   A feature observation in bundle adjustment, from
   :cite:`moore09`

Bundle adjustment in ISIS is performed with the ``jigsaw`` executable.
It generally follows the method described
in :cite:`triggs00` and determines the best camera
parameters that minimize the projection error given by

.. math::

     {\bf \epsilon} = \sum_k\sum_j(I_k-I(C_j, X_k))^2

where :math:`I_k` are the tie points on the image plane, :math:`C_j` are the
camera parameters, and :math:`X_k` are the 3D positions associated with features
:math:`I_k`. :math:`I(C_j, X_k)` is an image formation model (i.e. forward
projection) for a given camera and 3D point. To recap, it projects the 3D point,
:math:`X_k`, into the camera with parameters :math:`C_j`. 

This produces a predicted image location for the 3D point that is compared
against the observed location, :math:`I_k`. It then reduces this error with the
Levenberg-Marquardt algorithm (LMA). Speed is improved by using sparse methods
as described in :cite:`hartley04`, :cite:`konolige:sparsesparse`, and
:cite:`cholmod`.

The cost function above has a fundamental limitation. Collapsing all cameras
and 3D points to a single point makes it zero, as does applying the same
translation to all cameras and points. Minimizing the reprojection error alone
constrains the geometric shape of the solution, but not its absolute scale and
translation.

ISIS attempts to fix this problem by adding two additional cost
functions to bundle adjustment. First of which is

.. math::

     {\bf \epsilon} = \sum_j(C_j^{initial}-C_j)^2. 

This constrains camera parameters to stay relatively close to their initial
values. Second, a small handful of 3D ground control points (:numref:`bagcp`)
can be chosen by hand and added to the error metric as

.. math::

     {\bf \epsilon} = \sum_k(X_k^{gcp}-X_k)^2 
     
to constrain these points to known locations in the planetary coordinate frame.
A physical example of a ground control point could be the location of a lander
that has a well known location. GCPs could also be hand-picked points against a
highly regarded and prior existing map such as the THEMIS Global Mosaic or the
LRO-WAC Global Mosaic.

Like other iterative optimization methods, there are several conditions that
will cause bundle adjustment to terminate. When updates to parameters become
insignificantly small or when the error, :math:`{\bf \epsilon}`, becomes
insignificantly small, then the algorithm has converged and the result is most
likely as good as it will get. However, the algorithm will also terminate when
the number of iterations becomes too large in which case bundle adjustment may
or may not have finished refining the parameters of the cameras.

.. _ba_example:

Tutorial: Processing Mars Orbital Camera images
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

This tutorial for ISIS's bundle adjustment tools is taken from
:cite:`lunokhod:controlnetwork` and
:cite:`lunokhod:gcp`. These tools are not a product of NASA
nor the authors of Stereo Pipeline. They were created by USGS and their
documentation is available at :cite:`isis:documentation`.

What follows is an example of bundle adjustment using two MOC images of Hrad
Vallis. The images E02/01461 and M01/00115 are used, the same as in
:numref:`moc_tutorial`. These images are available from NASA's PDS (the ISIS
``mocproc`` program operates on either the IMQ or IMG format files, the
``.imq`` is used below in the example).

Ensure that ISIS and its supporting data is installed, per :numref:`planetary_images`,
and that ``ISISROOT`` and ``ISIS3DATA`` are set. The string ``ISIS>`` is not 
part of the shell commands below, it just indicates that the commands are
run in an ISIS environment.

Fetch the MOC images anc convert them to ISIS cubes.

::

     ISIS> mocproc from=E0201461.imq to=E0201461.cub mapping=no
     ISIS> mocproc from=M0100115.imq to=M0100115.cub mapping=no

Note that the resulting images are not map-projected. That because bundle
adjustment requires the ability to project arbitrary 3D points into the camera
frame. The process of map-projecting an image dissociates the camera model from
the image. Map-projecting can be perceived as the generation of a new infinitely
large camera sensor that may be parallel to the surface, a conic shape, or
something more complex. That makes it extremely hard to project a random point
into the camera's original model. The math would follow the transformation from
projection into the camera frame, then projected back down to surface that ISIS
uses, then finally up into the infinitely large sensor. ``Jigsaw`` does not
support this and thus does not operate on map-projected images. 

ASP's ``bundle_adjust`` program, however, can create and match features
on mapprojected images, and then project those into the original images
(:numref:`mapip`).

These images need further preparation before the tie-point measurements can
be created. The following commands will add a vector
layer to the cube file that describes its outline on the globe. It will
also create a data file that describes the overlapping sections between
files.

::

     ISIS> footprintinit from=E0201461.cub
     ISIS> footprintinit from=M0100115.cub
     ISIS> ls *.cub > cube.lis
     ISIS> findimageoverlaps from=cube.lis overlaplist=overlap.lis

At this point, the measurements can be generated. This
is a three step process that requires defining a geographic pattern for
the layout of the points on the groups, an automatic registration pass,
and finally a manual clean up of all measurements. Creating the ground
pattern of measurements is performed with ``autoseed``. It requires a
settings file that defines the spacing in meters between measurements.
For this example, write the following text into a *autoseed.def* file.

::

     Group = PolygonSeederAlgorithm
           Name = Grid
           MinimumThickness = 0.01
           MinimumArea = 1
           XSpacing = 1000
           YSpacing = 2000
     End_Group

The minimum thickness defines the minimum ratio between the sides of the
region that can have points applied to it. A choice of 1 would define a
square and anything less defines thinner and thinner rectangles. The
minimum area argument defines the minimum square meters that must be in
an overlap region. The last two are the spacing in meters between
control points. Those values were specifically chosen for this pair so
that about 30 measurements would be produced from ``autoseed``. Having
more control points just makes for more work later on in this process.
Run ``autoseed`` as follows.

::

     ISIS> autoseed fromlist=cube.lis overlaplist=overlap.lis      \
               onet=control.net deffile=autoseed.def networkid=moc \
               pointid=vallis???? description=hrad_vallis

Note the option ``pointid=vallis????``. It must be used verbatim. This command
will create ids that will look like ``vallis0001``, ``valis0002``, potentially
up to ``vallis9999``. The number of question marks will control hom many
measurements are created. See `autoseed
<https://isis.astrogeology.usgs.gov/Application/presentation/PrinterFriendly/autoseed/autoseed.html>`_'s
manual page for more details.

Inspect this control network with 
`qnet <https://isis.astrogeology.usgs.gov/Application/presentation/Tabbed/qnet/qnet.html>`_. Type "qnet" in a terminal, with
no options. A couple of windows will pop up. From the *File* menu of the
``qnet`` window, click on *Open control network and cube list*. Open the
file ``cube.lis``. From the same dialog, open ``control.net``. 

Click on ``vallis0001`` in the Control Network Navigator window, then click on
``view cubes``. This will show the illustration below. 
 
.. figure:: images/qnet/Qnet_AfterAutoseed_400px.png
   :name: after_autoseed
   :alt: Autoseed visualization

   A visualization of the features laid out by ``autoseed`` in ``qnet``.
   Note that the marks do not cover the same features between images.
   This is due to the poor initial SPICE (camera pose) data for MOC images.

The next step is to perform auto registration of these features between the two
images using `pointreg
<https://isis.astrogeology.usgs.gov/Application/presentation/Tabbed/pointreg/pointreg.html>`_.
This program also requires a settings file that describes how to do the
automatic search. Copy the text box below into a *autoRegTemplate.def* file.

::

      Object = AutoRegistration
       Group = Algorithm
         Name         = MaximumCorrelation
         Tolerance    = 0.7
       EndGroup

       Group = PatternChip
         Samples = 21
         Lines   = 21
         MinimumZScore = 1.5
         ValidPercent = 80
       EndGroup

       Group = SearchChip
         Samples = 75
         Lines   = 1000
       EndGroup
     EndObject

The search chip defines the search range for which ``pointreg`` will
look for matching images. The pattern chip is simply the kernel size of
the matching template. The search range is specific for this image pair.
The control network result after ``autoseed`` had a large vertical
offset on the order of 500 pixels. The large misalignment dictated the
need for the large search in the lines direction. Use ``qnet`` to get an
idea of what the pixel shifts look like in the stereo pair, to help decide
on a search range. In this example, only one measurement failed
to match automatically. Here are the arguments to use in this example of
``pointreg``.

::

     ISIS> pointreg fromlist=cube.lis cnet=control.net             \
                onet=control_pointreg.net deffile=autoRegTemplate.def

The third step is to verify the measurements in ``qnet``, and, if necessary,
apply manual corrections. Type ``qnet`` in the terminal and then open
*cube.lis*, followed by *control_pointreg.net*. From the Control Network
Navigator window, click, as before, on the first point, *vallis0001*. That opens
a third window called the Qnet Tool. That window can play a flip animation
that shows the alignment of the feature between the two images. Correcting
a measurement is performed by left clicking in the right image, then clicking
*Save Measure*, and finally finishing by clicking *Save Point*.

In this tutorial, measurement 0025 ended up being incorrect. This number may
vary with different settings, or if the MOC SPICE (camera pose) data has
improved since this writing. When finished, go back to the main Qnet
window. Save the final control network as *control_qnet.net* by clicking on
*File*, and then *Save As*.

.. figure:: images/qnet/Qnet_AfterQnetManual_400px.png
   :name: after_manual
   :alt: After Qnet

   A visualization of the features after manual editing in ``qnet``.
   Note that the marks now appear in the same location between images.

Once the control network is finished, it is finally time to start bundle
adjustment. Here's how ``jigsaw`` is called::

     ISIS> jigsaw                                  \
             fromlist           = cube.lis         \
             update             = yes              \
             twist              = no               \
             radius             = yes              \
             point_radius_sigma = 1000             \
             cnet               = control_qnet.net \
             onet               = control_ba.net

The update option specifies that the camera pointing should be updated if
bundle adjustment converges. The ``twist = no`` option says to not solve for
the camera rotation about the camera bore. That property is usually very well
known as it is critical for integrating an image with a line-scan camera. The
``radius = yes`` setting means that the radius of the 3D features can be solved
for. Using ``radius = no`` will force the points to use height values from
another source, usually LOLA or MOLA. The ``point_radius_sigma`` option defines
the uncertainty of the radius of the 3D points, in units of meter.

The above command will print out diagnostic information from
every iteration of the optimization algorithm. The most important
feature to look at is the *sigma0* value. It represents the mean of
pixel errors in the control network. In this run, the initial error was
1065 pixels and the final solution had an error of 1.1 pixels.

Producing a DEM using the newly created camera corrections is the same
as covered in the Tutorial. When using ``jigsaw``, it modifies
a copy of the SPICE data that is stored internally to the cube file.

Thus, to create a DEM using the correct camera geometry, no extra information
needs to be given to ``parallel_stereo``, since it is already contained in
the camera files.

More information is in the `jigsaw documentation
<https://isis.astrogeology.usgs.gov/Application/presentation/Tabbed/jigsaw/jigsaw.html>`_.
See :numref:`control_network` for how to use the resulting control network in
``bundle_adjust``.

In the event a mistake has been made, ``spiceinit`` will overwrite the SPICE
data inside a cube file and provide the original uncorrected camera pointing.
It can be invoked on each cub file as::

     ISIS> spiceinit from=image.cub

In either case, then one can run stereo::

     ISIS> parallel_stereo              \
             --stereo-algorithm asp_mgm \
             --subpixel-mode 9          \
             E0201461.cub M0100115.cub  \
             stereo/run
     
See :numref:`nextsteps` for how to improve the quality of stereo
correlation results (at the expense of speed), how to create a DEM,
etc.

.. _jigsaw_cnet_details:

Using the ISIS cnet format in ASP
---------------------------------

ASP's ``bundle_adjust`` program can read and write control networks in the ISIS
format (and they are read by ``jitter_solve`` as well). A basic overview of how
this works is in :numref:`jigsaw_cnet`. This section provides more details.

A priori surface points will be read and written back (they may change only in
special cases, see below). Adjusted surface points will be read, optimized, then
written back. 

For constrained surface points, the constraint will be relative to the a priori
surface points. These will be used with sigmas from adjusted surface points, as
the a priori sigmas are on occasion negative, and likely the adjusted sigmas are
more up-to-date. 

Constrained surface points are treated as GCP in ``bundle_adjust``
(:numref:`bagcp`), so smaller sigmas result in more weight given to the
discrepancy betwen surface points being optimized and a priori surface points.

Fixed surface points will be set to the a priori values and kept fixed during
the optimization. 

Any input points that are flagged as ignored or rejected will be treated as
outliers and will not be used in the optimization. They will be saved the same
way. Additional points may be tagged as outliers during optimization. These will
be flagged as ignored and rejected on output.

Partially constrained points will be treated as free points during the
optimization, but the actual flags will be preserved on saving.

Control measure sigmas are read and written back. They will be used in the
optimization. If not set in the input file, they will be assigned the value 1.0
by ``bundle_adjust``, and it is this value that will be saved. 

Pixel measurements will have 0.5 subtracted on input, and then added back on
output. 

If ``bundle_adjust`` is invoked with GCP files specified separately in ASP's GCP
format, the GCP will be appended to the ISIS control network and then saved
together with it. These points will be treated as constrained (with provided
sigmas and a priori surface values), unless the sigmas are set to the precise
value of 1e-10, or when the flag ``--fix-gcp-xyz`` is used, in which case they
will be treated as fixed both during optimization and when saving to the ISIS
control network file. (For a small value of sigma, GCP are practically fixed in
either case.)

Using the ``bundle_adjust`` options ``--initial-transform`` and
``--input-adjustments-prefix`` will force the recomputation of a priori points
(using triangulation), as these options can drastically change the cameras. 

A priori points will change if ``--heights-from-dem`` is used
(:numref:`heights_from_dem`). The sigmas will be set to what is provided via the
``--heights-from-dem-uncertainty`` option.

If exporting match files from an ISIS control network (option
``--output-cnet-type match-files``), constrained and fixed points won't be
saved, as ASP uses GCP files for that. Saved match files will have the rest of
the matches, and clean match files will have only the inliers. Any sigma values
and surface points from the control network will not be saved. 
