.. _dem2gcp:

dem2gcp
-------

This program generates GCP (:numref:`bagcp`) based on densely measuring the
misregistration and/or warping between two DEMs, which helps correct these
effects. The cause is usually inaccuracies in camera extrinsics or intrinsics,
including lens distortion.

The approach is as follows. The dense disparity from an ASP-produced
misregistered or warped DEM to a correct reference DEM is found. This program
will take as input that disparity and interest point matches between the raw
images. It will find the ground point on the warped DEM (the approach is described
in :numref:`heights_from_dem`). The disparity then maps this position to the
reference DEM, creating GCP.

Bundle adjustment with intrinsics optimization
(:numref:`intrinsics_ground_truth`) or the jitter solver
(:numref:`jitter_solve`) can then be invoked with the GCP to correct the issues.

This program was motivated by the processing of historical images, particularly
the KH-7 and KH-9 panoramic images. See :numref:`kh9` for a recent example
that uses this program. It is also used with a planetary framing camera in the
TGO CaSSIS workflow (:numref:`cassis`).

ASP DEM creation
~~~~~~~~~~~~~~~~

Prepare the images and camera models, such as in :numref:`kh9` or :numref:`kh7`.
This workflow expects the cameras to already incorporate any prior alignment or
adjustments. Bundle adjustment (:numref:`bundle_adjust`) can apply such
transforms for Pinhole (:numref:`pinholemodels`), CSM (:numref:`csm`), and
OpticalBar (:numref:`panoramic`) cameras.

Mapproject (:numref:`mapproject`) the images at the same appropriate resolution
(close to native image GSD) onto the reference DEM.

Use a local projection for mapprojection, such as UTM or stereographic. Run
stereo with the mapprojected images (:numref:`mapproj-example`). Use the
``asp_mgm`` algorithm with ``--subpixel-mode 9``
(:numref:`stereo_alg_overview`). This will ensure the best quality. If more than
two images, pairwise stereo can be run and the DEMs can be mosaicked with
``dem_mosaic`` (:numref:`dem_mosaic`).

Overlay the mapprojected images, produced DEM, and reference DEM in
``stereo_gui`` (:numref:`stereo_gui`). These should be roughly in the same
place, but with some misregistration or warping.

Ensure ``parallel_stereo`` was invoked to generate dense matches from disparity
(:numref:`dense_ip`). It is suggested to use ``--num-matches-from-disparity
100000`` or so. That is a very large number of interest points, but will help
produce sufficient GCP later on. 

The number of matches can be reduced later for bundle adjustment with the option
``--max-pairwise-matches``, and fewer GCP can be created with ``dem2gcp``
as described below.

The dense match files should follow the *naming convention* for the original raw
images (:numref:`ba_match_files`). Sufficiently numerous sparse matches, as produced
by bundle adjustment, will likely work as well.

Comparison with the reference DEM
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. figure:: ../images/kh7_dem_vs_ref.png
   :name: kh7_dm_vs_ref
   
   A low-resolution KH-7 DEM produced by ASP (left) and a reference DEM (right).
   These must be visually similar and with enough features for ``dem2gcp`` to work.
   The DEMs can be overlaid to see if there is significant local warping.

Some hole-filling and blur can be applied to the ASP DEM with ``dem_mosaic``
(:numref:`dem_mosaic_blur` and :numref:`dem_mosaic_extrapolate`).

For example::

    gdal_translate -r average -outsize 50% 50% dem.tif dem_small.tif
    
can reduce the resolution. This likely will do a better job than ``gdalwarp``,
which uses interpolation. 

The two DEMs must be re-gridded to the same local projection and grid size.
Example (adjust the projection center)::

   proj='+proj=stere +lat_0=27.909 +lon_0=102.226 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs'
   gdalwarp -tr 20 20 -t_srs "$proj" -r cubicspline dem_in.tif dem_out.tif

It is not required that the produced DEMs have precisely the same extent, but
this is strongly advised. This helps with visualizing the disparity between
the DEMs (see below) and allows for manual control of disparity via
``--corr-search`` (:numref:`search_range`). The ``gdalwarp`` ``-te`` option can
produce datasets with a given extent.

The DEMs should be hillshaded. It is suggested to use the GDAL
(:numref:`gdal_tools`) hillshading method, as it is more accurate than ASP's own
``hillshade`` (:numref:`hillshade`). Here's an example invocation, to be applied
to each DEM::

    gdaldem hillshade   \
      -multidirectional \
      -compute_edges    \
      input_dem.tif     \
      output_dem_hill.tif

Inspect the hillshaded images in ``stereo_gui``. They should be similar enough
in appearance and with a good range of values.

Consider adjusting the lighting azimuth and elevation in the hillshade program
to get good contrast. See the options ``-az`` and ``-alt`` in ``gdaldem
hillshade``, and ``-a`` and ``-e`` in ASP's ``hillshade``.

Find the dense disparity from the warped hillshaded DEM to the reference
hillshaded DEM with ASP's correlator mode (:numref:`correlator-mode`)::

  parallel_stereo              \
    --correlator-mode          \
    --stereo-algorithm asp_mgm \
    --subpixel-mode 9          \
    --ip-per-tile 500          \
    warped_hill.tif            \
    ref_hill.tif               \
    warp/run

The order of hillshaded images here is very important. Increase
``--ip-per-tile`` if not enough matches are found. One could consider
experimenting with ASP's various stereo algorithms
(:numref:`stereo_alg_overview`).

Inspect the bands of the produced disparity image ``warp/run-F.tif``. This
requires extracting the horizontal and vertical disparities, and masking the
invalid values, as in :numref:`mask_disparity`. These can be visualized, for
example, as follows::

    stereo_gui --colorbar      \
      --min -100 --max 100     \
      warp/run-F_b1_nodata.tif \
      warp/run-F_b2_nodata.tif

Running ``dem2gcp``
~~~~~~~~~~~~~~~~~~~

This command must be invoked with the warped ASP DEM and the reference DEM whose
hillshaded versions were used to produce the disparity. Do not use here DEMs
before cropping/regridding/blur applications, as those are not consistent with
the disparity.

:: 

    dem2gcp                                            \
      --warped-dem asp_dem.tif                         \
      --ref-dem ref_dem.tif                            \
      --warped-to-ref-disparity warp/run-F.tif         \
      --left-image left.tif                            \
      --right-image right.tif                          \
      --left-camera left.tsai                          \
      --right-camera right.tsai                        \
      --match-file dense_matches/run-left__right.match \
      --max-pairwise-matches 50000                     \
      --max-num-gcp 20000                              \
      --gcp-sigma 1.0                                  \
      --output-gcp out.gcp

Here we passed in the left and right raw images, the latest left and right
camera models that produced the warped DEM, and the dense matches between the
raw images. 

If there are more than two images, the "warped" DEM can be produced, for
example, by merging with ``dem_mosaic`` (:numref:`dem_mosaic`) individual
pairwise stereo DEMs (as long as these are consistent). Then, this program can
be called for the full image set as in :numref:`dem2gcp_multi_image`.
Alternatively, this tool can be invoked pairwise for individual stereo DEMs,
creating many GCP files.

The match file need not have dense matches. It is only assumed that there are
many and well-distributed. Dense matches are produced from the disparity, so they
are usually clean. Otherwise, one should consider clean match files loaded with
the option ``--clean-match-files-prefix``, as bundle adjustment is sensitive to
inaccurate GCP.

All produced GCP files should be passed together with all images and cameras to
``bundle_adjust``, as shown below.

Consider using the option ``--max-disp`` if the disparity has portions that are
not accurate, such as when the ASP DEM and reference DEM were acquired at
different times and too much changed on the ground.

Note the options ``--max-num-gcp`` and ``--max-pairwise-matches`` above. These
are off by default.

.. figure:: ../images/dem2gcp_ip_vs_gcp.png
   :name: dem2gcp_ip_vs_gcp
   
   Interest point matches (left, in red) and produced GCP (right), on top of the raw images.
   Flat areas do not have GCP. Plotted with ``stereo_gui`` (:numref:`stereo_gui`). 

Plotted in :numref:`dem2gcp_ip_vs_gcp` are the interest point matches and the
resulting GCP. Their number is likely excessive here, though the bigger concern
is if they are lacking over featureless terrain. 

Solving for extrinsics and intrinsics
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

We employ the recipe from :numref:`heights_from_dem`, that mostly addresses
the vertical component of disagreement between the ASP-produced and reference
DEMs. The added GCP mostly address the horizontal component.

The most recent bundle-adjusted and aligned cameras can be converted to use the
RPC lens distortion model (:numref:`rpc_distortion`) as in
:numref:`convert_pinhole_model`. Or, the cameras can be used as is.

If solving for intrinsics and using RPC lens distortion, as of build 2026/11
(:numref:`release`) the coefficients are optimized directly from their initial
values, including zero. In older builds the small RPC coefficients had to be
changed manually to be at least 1e-7, or set via ``--min-distortion``,
otherwise they would not get optimized. Here, RPC of degree 3 is used. A higher
degree can be employed, either initially, or for subsequent iterations.

The command when it is desired to refine the intrinsics as well::

    bundle_adjust                                 \
      left_image.tif right_image.tif              \
      left_rpc_camera.tsai right_rpc_camera.tsai  \
      --inline-adjustments                        \
      --solve-intrinsics                          \
      --intrinsics-to-float all                   \
      --intrinsics-to-share none                  \
      --num-iterations 100                        \
      --match-files-prefix dense_matches/run      \
      --max-pairwise-matches 10000                \
      --remove-outliers-params '75.0 3.0 100 100' \
      --heights-from-dem ref_dem.tif              \
      --heights-from-dem-uncertainty 250          \
      out.gcp                                     \
      -o ba_rpc_gcp_ht/run

Clean matches are preferable when they do not come from the disparity.
Use ``--clean-match-files-prefix`` instead of ``--match-files-prefix`` in that
case.

Care must be taken to ensure that GCP are not overwhelmed by other constraints.
See :numref:`gcp_vs_tri` for a discussion.

This invocation can be sensitive to inaccurate GCP, as those do not use a robust
cost function. That is why GCP should be produced with clean match files
(:numref:`ba_match_files`), and the outlier filtering threshold used to create
those clean matches (``--remove-outliers-params``, :numref:`ba_options`) should
be no more than 5 to 10 pixels. Consider also using the ``bundle_adjust`` option
``--max-gcp-reproj-err`` (:numref:`ba_options`) to remove worst GCP outliers.
The option ``--max-disp`` for ``dem2gcp`` can help with this as well.

Examine the pixel residuals before and after bundle adjustment
(:numref:`ba_err_per_point`) in ``stereo_gui`` as::

  stereo_gui --colorbar --min 0 --max 10             \
    ba_rpc_gcp_ht/run-initial_residuals_pointmap.csv \
    ba_rpc_gcp_ht/run-final_residuals_pointmap.csv

It should be rather obvious to see which residuals are from the GCP. These are
also flagged in those csv files.

.. figure:: ../images/kh7_orig_vs_opt.png
   :name: kh7_orig_vs_opt

   Difference between the ASP DEM and reference DEM. The vertical range is -1000
   m to 1000 m. From left-to-right: (a) no distortion modeling (b) modeling
   distortion with RPC of degree 3 and optimizing with ``--heights-from-dem``
   (c) additionally, use the GCP produced by ``dem2gcp``. The differences are
   found with ``geodiff`` (:numref:`geodiff`) and plotted with ``stereo_gui``.

.. figure:: ../images/kh7_dem.png
   :name: kh7_fig2
   
   The unwarped ASP DEM that results in the right-most difference in the above
   figure (within the green polygon), on top of the reference DEM. 

Then, one can rerun stereo with the optimized cameras and the original images
(again with the option ``--prev-run-prefix``, or by doing a new run from
scratch). The results are in :numref:`kh7_orig_vs_opt`. The warping is much
reduced but not eliminated. 

Solving for jitter
~~~~~~~~~~~~~~~~~~

For linescan cameras, the jitter solver can be invoked instead with a very
similar command to the above (:numref:`jitter_solve`). An example
is in :numref:`kh9`.

Both ``bundle_adjust`` and ``jitter_solve`` accept the images and cameras via
``--image-list`` and ``--camera-list``, and both write such lists in their
output directory, with the latest cameras. When a linescan camera has both lens
distortion and jitter, the two can be refined in alternating passes, with each
tool using the previous tool's output lists.

.. _gcp_vs_tri:

Balancing GCP against other constraints
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

When using GCP from ``dem2gcp`` in ``bundle_adjust`` or ``jitter_solve``,
triangulated points that lack GCP are still constrained by
``--heights-from-dem`` or ``--tri-weight`` (:numref:`ba_options`). Both of these
anchor such points to their initial (potentially not-overly-correct yet)
positions. If these points greatly outnumber the GCP, or have smaller
uncertainties than GCP, they can dominate the solution and prevent the GCP from
correcting the cameras.

The option ``--max-gcp-to-tri-points-ratio`` (in ``bundle_adjust`` and
``jitter_solve``) reduces the GCP to at most this ratio times the triangulated
point count, which is helpful for large networks. In ``jitter_solve``, see also
``--max-num-tri-points`` and ``--max-anchor-points-to-tri-points-ratio``, which
bound the triangulated points and the anchor points as well
(:numref:`jitter_anchor_points`).

In addition:

- Use a smaller value of ``--max-pairwise-matches`` and check how many triangulated
  points without GCP have been loaded, vs GCP.
- Increase ``--heights-from-dem-uncertainty`` so the DEM constraint is weaker.
- Use a small value of ``--gcp-sigma``. It is however suggested not to have
  this under one GSD.
- Be aware that ``--tri-weight`` has the same anchoring effect as
  ``--heights-from-dem`` and should be used with the same caution. Though this
  constraint is usually weak and should not be an issue if triangulated points
  without GCP are not more than ones with GCP.

.. _dem2gcp_multi_image:

Multiple images and cameras
~~~~~~~~~~~~~~~~~~~~~~~~~~~

This program can work with multiple images, cameras, and match files, as long as
the "warped" DEM is consistent with these datasets. In particular, this DEM can
even be produced with Shape-from-Shading (:numref:`sfs`).

The match files can be specified via ``--match-files-prefix`` or
``--clean-match-files-prefix``, in the manner of ``bundle_adjust``
(:numref:`ba_match_files`).

:: 

    dem2gcp                                    \
      --warped-dem asp_dem.tif                 \
      --ref-dem ref_dem.tif                    \
      --warped-to-ref-disparity warp/run-F.tif \
      --image-list image_list.txt              \
      --camera-list camera_list.txt            \
      --clean-match-files-prefix matches/run   \
      --max-pairwise-matches 50000             \
      --max-num-gcp 100000                     \
      --gcp-sigma 1.0                          \
      --output-gcp out.gcp

Here, the entries in the camera list are usually after bundle adjustment, and
the ``matches/run`` prefix points to the interest point matches, such as
produced by ``bundle_adjust``, or with dense matching (:numref:`dense_ip`).

As before, care should be taken that the matches are clean. See
:numref:`gcp_vs_tri` for how to ensure GCP are not overwhelmed by other
constraints.

The value of ``--gcp-sigma`` should be on the order of the ground sample distance
(in meters), to ensure that GCP provide strong constraints in bundle adjustment.

The value in ``--max-pairwise-matches`` can be reduced if there is a large number of
pairs of images.

The produced GCP file can then be passed to ``bundle_adjust`` or ``jitter_solve``
with the same lists of images, cameras, and match files.

.. _dem2gcp_transform_gcp:

Transforming existing GCP files
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Existing GCP files whose ground coordinates were measured on the warped DEM
can be passed in with ``--input-gcp-list``. The argument is a plain text file
with one GCP file path per line. The ground coordinate of each input GCP is
mapped through the disparity to the reference DEM (the same transform applied to
the match-derived points), and the resulting GCP are appended to the output GCP
file.

In the example below we transform only the input GCP, without generating any
match-derived GCP, by setting ``--max-pairwise-matches 0``. In that case
``--match-file``, ``--match-files-prefix``, and ``--clean-match-files-prefix``
are not required, and any value set is ignored.

::

    ls warped_gcp1.gcp warped_gcp2.gcp > input_gcp_list.txt

    dem2gcp                                    \
      --warped-dem asp_dem.tif                 \
      --ref-dem ref_dem.tif                    \
      --warped-to-ref-disparity warp/run-F.tif \
      --image-list image_list.txt              \
      --camera-list camera_list.txt            \
      --input-gcp-list input_gcp_list.txt      \
      --max-pairwise-matches 0                 \
      --max-num-gcp 100000                     \
      --gcp-sigma 1.0                          \
      --output-gcp out.gcp

The images referenced in the input GCP files must appear in the current image
list; otherwise a warning is printed and those measurements are skipped.

Match files and ``--input-gcp-list`` can also be used together in a single
invocation; the options ``--gcp-sigma`` (or ``--gcp-sigma-image``) and
``--max-num-gcp`` then apply to the combined set of match-derived and input
GCP.

For finer control over weighting, ``dem2gcp`` can be invoked twice: once with
match files to produce match-derived GCP (with one ``--gcp-sigma``), and once
with ``--input-gcp-list`` and ``--max-pairwise-matches 0`` to transform the
input GCP (with a different ``--gcp-sigma``). Both output files can then be
passed to ``bundle_adjust`` (:numref:`bundle_adjust`) or ``jitter_solve``
(:numref:`jitter_solve`).

Command-line options
~~~~~~~~~~~~~~~~~~~~
  
--warped-dem <string (default: "")>
    The DEM file produced by stereo, that may have warping due to unmodeled distortion.
    
--ref-dem <string (default: "")>
    The reference DEM file, which is assumed to be accurate.

--warped-to-ref-disparity <string (default: "")>
    The stereo disparity from the warped DEM to the reference DEM (use the first
    band of the hillshaded DEMs as the inputs for the disparity).

--left-image <string (default: "")>
    The left raw image that produced the warped DEM.
    
--right-image <string (default: "")>
    The right raw image that produced the warped DEM.
    
--left-camera <string (default: "")>
    The left camera that was used for stereo.    
    
--right-camera <string (default: "")>
    The right camera that was used for stereo.

--match-file <string (default: "")>
    The match file between the left and right raw images.
    
--image-list <string (default: "")>
    A file containing the list of images, when they are too many to specify on
    the command line. Use space or newline as separator. See also
    ``--camera-list``.

--camera-list <string (default: "")>
    A file containing the list of cameras, when they are too many to specify on
    the command line. If the images have embedded camera information, such as
    for ISIS, this file may be omitted, or specify the image names instead of
    camera names.

--match-files-prefix <string (default: "")>
    Use the match files with this prefix.

--clean-match-files-prefix <string (default: "")>
    Use as input ``*-clean.match`` files with this prefix.

--max-pairwise-matches <int (default: -1)>
    If positive, reduce the number of matches to load from any given match file to at 
    most this value.

--gcp-sigma <double (default: 1.0)>
    The sigma to use for the GCP points. A smaller value will give to GCP more
    weight. This should be a fraction of the image ground sample distance.
    Measured in meters. See also ``--gcp-vertical-sigma`` and
    ``--gcp-sigma-image``.

--gcp-vertical-sigma <double (default: -1.0)>
    If positive, use this sigma (in meters) for the vertical (third) GCP
    coordinate instead of ``--gcp-sigma`` or ``--gcp-sigma-image``. The GCP
    file then records that its sigmas are along North, East, and Up, and
    :ref:`bundle_adjust` and :ref:`jitter_solve` require
    ``--use-neu-gcp-error`` with it (:numref:`ba_use_gcp`).

--output-gcp <string (default: "")>
    The produced GCP file with ground coordinates from the reference DEM.
    
--max-num-gcp <int (default: -1)>
    The maximum number of GCP to write. If negative, all GCP are written. If
    more than this number, a random subset will be picked. The same subset will
    be selected if this program is called again.

--max-disp <double (default: -1.0)>
    If positive, flag a disparity whose norm is larger than this as erroneous
    and do not use it for creating GCP. Measured in pixels. See also option ``--max-gcp-reproj-err`` in ``bundle_adjust`` (:numref:`ba_options`).

--gcp-sigma-image <string (default: "")>
    Given a georeferenced image with float values, for each GCP find its
    location in this image and closest pixel value. Let the GCP sigma be that
    value. Skip GCP that result in values that are no-data or are not positive.
    This overrides ``--gcp-sigma``.

--search-len <int (default: 0)>
    How many DEM pixels to search around to find a valid DEM disparity (pick the
    closest). This may help with a spotty disparity but should not be overused.

--input-gcp-list <string (default: "")>
    A file containing a list of existing GCP files (one per line), with ground
    coordinates measured on the warped DEM. The ground coordinate of each input
    GCP is mapped via the disparity to the reference DEM, and the resulting GCP
    are appended to the output GCP file. The options ``--gcp-sigma`` and ``--max-num-gcp``
    apply to the combined set. A warning is issued for images referenced by
    the input GCP that are not in the image list.

-v, --version
    Display the version of software.

-h, --help
    Display this help message.

