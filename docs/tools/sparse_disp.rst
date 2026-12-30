.. _sparse_disp:

sparse_disp
-----------

The ``sparse_disp`` program creates a low-resolution initial disparity
(``D_sub.tif``, :numref:`out_corr_files`) from the full-resolution stereo
images, computed at a sparse set of pixels for speed. This is meant for
difficult terrain, such as snow or ice, where the subsampled images used by the
default seed approach appear blank (:numref:`d_sub_corr`). It can also produce a
disparity at the full resolution of the images but on a sparse grid
(:numref:`dsub_match`).

This program is invoked automatically by :ref:`parallel_stereo` with the option
``--corr-seed-mode 3``, and is customized with the ``parallel_stereo`` option
``--sparse-disp-options``.

An example is in :numref:`sparse_disp_example`.

``sparse_disp`` is written in Python and uses the ``numpy``, ``scipy``, and
``gdal`` modules.

Installation
~~~~~~~~~~~~

As of the 2026/06 build (:numref:`release`), the needed Python modules ship with
ASP, so no separate installation or environment setup are required.

For older builds, the ``numpy``, ``scipy``, and ``gdal`` Python modules must be
available. It is important to use the same version of ``python``, ``numpy``, and
``gdal`` as in ASP. Make adjustments below and then run::

    conda create -n sparse_disp -c conda-forge \
      python=3.12.2 numpy=1.26.4 gdal=3.8.1 scipy

ASP is told where to find these modules via::

    export ASP_PYTHON_MODULES_PATH=$HOME/miniconda3/envs/sparse_disp/lib/python3.x/site-packages

Adjust the ``conda`` installation location and ``python`` version as needed.

If ASP is installed with ``conda`` (:numref:`conda_intro`), and the ISIS version
is at least 9.0.0, the ASP environment already has all the needed modules. Then
``ASP_PYTHON_MODULES_PATH`` can point to the ``site-packages`` directory of the
ASP conda environment.

.. _dsub_match:

Producing sub-pixel matches
~~~~~~~~~~~~~~~~~~~~~~~~~~~

By default ``sparse_disp`` creates only the low-resolution seed disparity. It
can instead be run as a standalone tool to produce sub-pixel *matches*, with
uncertainty, on a uniform coarse grid, at the full resolution of the input
images. This is useful when sparse but accurate correspondences are needed,
without the cost of full dense correlation.

Sample invocation
^^^^^^^^^^^^^^^^^

::

    sparse_disp left.tif right.tif      \
      output/run                        \
      --coarse 100 --fine 100           \
      --subpixel-mode 20                \
      --metric cramer_rao               \
      --save-match-file                 \
      --match-points-geopackage out.gpkg

Here, ``left.tif`` and ``right.tif`` are full-resolution images, such as the
``L.tif`` and ``R.tif`` produced by :ref:`parallel_stereo`. For best results,
the input images should be in reasonable alignment, or mapprojected with the
same grid size and projection.

The option ``--subpixel-mode 20`` fits a parabola around the correlation peak,
so each offset is computed to sub-pixel accuracy (:numref:`sparse_disp_subpixel`).
The default, ``--subpixel-mode 0``, leaves the offset at the integer peak, which
is the behavior used for the seed disparity.

The sampling rate is set with ``--coarse`` and ``--fine``. These are the coarsest
and finest *spacing* between search points, in pixels. They are a spacing, not a
count of points. A value of ``N`` means one point every ``N`` pixels, so about
``(width / N)`` by ``(height / N)`` points across the image. The grid is refined
from the coarse to the fine spacing only where neighboring disparities disagree.
To produce a *uniform* grid, set both to the same value ``N``.

The spacing is reduced automatically, that is, made finer, when the requested
value is too large for the image. This keeps a minimum number of points across
the smaller dimension. On a small image a value such as 100 may therefore be
lowered, with a printed message.

The usual outputs, ``D_sub.tif`` and ``D_sub_spread.tif``, are still written.
They are the low-resolution seed, gridded at ``--output_dec_scale`` times the
input pixel size, with disparities in those coarse pixels. With
a nonzero ``--subpixel-mode`` they are written as float, so the sub-pixel
fractions are kept. Otherwise they are integers. For accurate sub-pixel offsets at
full resolution use the match file or GeoPackage outputs below.

.. _sparse_disp_subpixel:

Sub-pixel modes
^^^^^^^^^^^^^^^

The integer correlation peak is refined with ``--subpixel-mode``. Mode 0 has the
same meaning as in stereo (:numref:`subpixel_options`). Modes 20 and up exist
only in this tool, and are numbered apart from the stereo modes, as they are
different methods.

- 0: The integer peak.
- 20: A parabola through the peak and its two neighbors, along each image axis.
  This is fast, but biased toward whole pixels (pixel locking). It differs from
  stereo subpixel mode 1 (:numref:`subpixel_options`), which fits a 2D surface
  to a 3 x 3 neighborhood of a different cost function.
- 21: Mode 20, then a Lucas-Kanade refinement of the shift, on the filtered
  images, with bicubic interpolation and normalized brightness. If the
  refinement fails, the mode 20 result is kept.
- 22: As 21, but the template may also stretch, shear, and rotate (an affine
  map).
- 23: Mode 20, then phase correlation with the subspace method of
  :cite:`hoge2003subspace`. The normalized cross-power spectrum of the
  template and the matching patch is approximated by a rank-one matrix, and a
  line is fit to the phase of each of its two factors, giving the shift along
  each axis.
- 24: Mode 20, then the correlation peak is located with the upsampled discrete
  Fourier transform of :cite:`guizar2008efficient`. The cross-power spectrum is
  divided by the square root of its magnitude, as in the generalized
  cross-correlation of :cite:`knapp1976generalized`.

In modes 21 to 24, if the refinement fails, the mode 20 result is kept. Modes
23 and 24 resample the second image at the current offset and repeat, until the
offset changes by less than 0.001 pixels.

Which mode is best depends on the images
(:numref:`sparse_disp_subpixel_compare`). In short, mode 22 is recommended when
the images may differ by rotation or scale, such as from terrain relief or a
different view. For orthoimages of the same view, modes 21 and 24 were as
precise and gave fewer outliers on changing ground. Mode 24 is the one to use
after the HOPC cost (:numref:`sparse_disp_cost_mode`).

The option ``--left-right-tol`` removes false matches. Each found location in
the second image is matched back to the first, over the same search range, and the
match is kept only if the two offsets agree within this many pixels. A value of 1
removed about 2% of the matches between optical and lidar images. That halved the
share of errors above 1 pixel, and reduced the 99th percentile error from 5.6 to
1.1 pixels. The check adds 35% to 85% to the run time.

The option ``--median-test`` removes matches whose offset differs from those of
their neighbors, with the normalized median test of
:cite:`westerweel2005universal`. The offset of each match is compared to the
median offset of its 8 nearest matches, scaled by the median deviation of
these from their median, plus 0.1 pixels for noise. A match is removed if this
ratio exceeds the given threshold along either axis. A value of 2 is typical.
On real images that change over time it reduced the share of matches off by
over half a pixel by 2 to 6 times (:numref:`sparse_disp_subpixel_compare`). It
is fast, and applies to the matches written with ``--save-match-file`` and
``--match-points-geopackage``.

.. _sparse_disp_subpixel_compare:

Comparison of the sub-pixel modes
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The modes were compared on images with a known shift and on real images of
several kinds of terrain. All used a 56 pixel template on a 32 pixel grid,
with the NCC cost, except where noted.

For a known shift, a 3 m lidar intensity image was averaged over blocks of
3 x 3 pixels, starting at the first pixel for one image and one or two pixels
over for the other. This gives a shift of a third or two thirds of a pixel,
without favoring any interpolation method. Noise, a brightness change, inverted
contrast, and an affine warp were then added.

The real images are Sentinel-2 red bands (10 m), each site on four cloud-free
dates of one orbit, which differ in sun angle, season, and change on the
ground. With no known offset, the score is the closure error. For dates A, B,
and C, the offset from A to B plus that from B to C must equal that from A to
C. The last site is a PlanetScope image of a dry lake bed, with the blue band
matched to the green one, and the score is the spread of the offsets.

The table gives the normalized median absolute deviation of the errors in
pixels, averaged over the two axes. For real images, ``--median-test 2`` was
used. The COSI-Corr frequency correlator :cite:`leprince2007automatic`, as in
geoCosiCorr3D, was run on the same images as an external reference, with its
own search, a 64 pixel window, and no HOPC cost.

=================================  =====  =====  =====  =====  =====  =========
Test                               20     21     22     23     24     COSI-Corr
=================================  =====  =====  =====  =====  =====  =========
Known shift                        0.021  0.006  0.006  0.013  0.008  0.017
Noise, 10% of image std            0.038  0.026  0.027  0.025  0.026  0.021
Noise, 40% of image std            0.095  0.088  0.095  0.072  0.079  0.045
Brightness change (gamma 0.4)      0.030  0.017  0.017  0.024  0.020  0.024
Inverted contrast, HOPC cost       0.038  n/a    n/a    0.007  0.004  0.066
Rotation 2 deg, scale 2%           0.176  0.170  0.023  0.126  0.148  n/a
City (Las Vegas)                   0.016  0.012  0.014  0.026  0.014  0.020
Desert mountains (Red Rock)        0.047  0.039  0.036  0.039  0.035  0.033
Canyon and forest (Grand Canyon)   0.061  0.046  0.041  0.051  0.041  0.043
Farmland (Imperial Valley)         0.051  0.049  0.062  0.067  0.051  0.060
Dry lake bed, blue vs green        0.082  0.088  0.092  0.140  0.104  0.143
=================================  =====  =====  =====  =====  =====  =========

Observations:

- On clean, well-textured images modes 21, 22, and 24 are the most precise.
  Mode 20 also has a bias toward whole pixels, of about 0.02 pixels, while the
  others have about 0.001 pixels.
- Only mode 22 handles a template that is rotated or scaled.
- Under strong noise, the phase correlation modes 23 and 24 do best.
- With inverted contrast, only the HOPC cost finds the matches, and the
  intensity-based modes 21 and 22 cannot be used after it. Modes 23 and 24
  refine these matches well, while the parabola is biased.
- Where the ground changes between dates, as on farmland, modes 22 and 23 give
  more outliers. On low-texture ground, mode 20 is best.
- COSI-Corr is on par with modes 22 and 24 on real images, and best under
  strong noise. It has a bias of about 0.02 pixels on the known shifts.

On a 2048 x 2048 pixel image with 3840 matches, using one core, mode 20 took 35
seconds, modes 21 and 22 about 58 seconds, and modes 23 and 24 about 65
seconds. The work is split over the processes by large tiles, so a small image
may use only about one core.

Where two different modes disagree by more than a tenth of a pixel or so, the
match is suspect. This can be used as a quality check.

.. _sparse_disp_cost_mode:

Cost mode
^^^^^^^^^

The option ``--cost-mode`` sets how a template (a small patch) in the first
image is compared with patches in the second image. It takes a numerical value
or a name. The values agree with the stereo ``--cost-mode``
(:numref:`stereodefault`).

- 2 or ``ncc`` (default): normalized cross-correlation (NCC) of the Laplacian of
  Gaussian filtered images.
- 5 or ``hopc``: the histogram of orientated phase congruency (HOPC) of
  :cite:`ye2017hopc`, for images from different sensors.

NCC fails when the two images have unrelated brightness, such as an optical
image and a lidar DSM.

HOPC compares edges rather than intensities, so the two images need only share
structure, such as streets and building outlines. For each pixel, it finds the
edge strength and orientation with the phase congruency of
:cite:`kovesi1999phase`, which does not depend on brightness or contrast. These
are summarized as orientation histograms over small blocks, and the similarity
is the NCC of these descriptors.

The use of ``sparse_disp`` for registering images to a lidar reference is shown
in :numref:`lidar_registration`.

Example::

    sparse_disp left.tif right.tif    \
      run/run                         \
      --cost-mode hopc --template 100 \
      --xsearch 140 --ysearch 140     \
      --coarse 50 --fine 50           \
      --subpixel-mode 20              \
      --left-right-tol 1              \
      --save-match-file

The option ``--left-right-tol`` removes false matches by matching back from the
second image to the first (:numref:`sparse_disp_subpixel`). In the test below,
it raised the share of correct HOPC matches from 61% to 68% against the DSM,
and from 46% to 54% against the hillshade, and added about 65% to the run time.
It can be omitted for speed, if the matches are used by a tool that is robust to
outliers, such as bundle adjustment (:numref:`how_ba_works`).

HOPC searches the full range at full resolution, so the search range should be
small. A template of 100 pixels is recommended. Subpixel modes 0, 20, 23, and
24 are supported. Modes 21 and 22 count on the two images having similar
intensities, which is not the case where HOPC is needed. Mode 24 is
recommended. It worked well when the contrast was inverted between the images,
but neither it nor mode 23 helped between lidar intensity and a hillshade of
the lidar DSM, where mode 20 was better
(:numref:`sparse_disp_subpixel_compare`).

HOPC was tested by matching a PlanetScope NIR image, mapprojected at 3 m, to
three lidar products on the same grid, over 4.5 km of urban area. The table
gives the fraction of matches within 1 pixel of the true location, which was
found by dense correlation of the image with the lidar intensity.

======================  =======  =======
Lidar product           NCC      HOPC
======================  =======  =======
Intensity               100%     98%
DSM                     30%      61%
DSM hillshade           0%       46%
======================  =======  =======

HOPC helps when the images are from different modalities. When they look alike,
NCC is preferred, as it was twice as precise and 12 times faster. HOPC fails in
featureless areas, so outliers must still be filtered.

.. _sparse_disp_outputs:

Saving the matches
~~~~~~~~~~~~~~~~~~

The invocations above save the correspondences as interest point matches. These
can be written in several formats. Each matched pair carries a localization
uncertainty (:numref:`sparse_disp_uncertainty`).

.. _sparse_disp_match:

Match files
^^^^^^^^^^^

The option ``--save-match-file`` writes the matches to an ASP ``.match`` file, in
full-resolution left and right pixel coordinates. The file name is formed
automatically from the output prefix and the input image names. This file can be
examined with :ref:`ipmatch` (option ``--binary-to-txt``).

The match file naming convention in :numref:`ba_match_files` is respected, though
this program does not implement the name-shortening of :numref:`match_file_naming`,
so excessively long input image file names should be avoided.

Using ``--matches-as-txt`` saves the matches instead as a plain text file
(:numref:`txt_match`), with the same naming convention but ending in ``.txt``.
Each line is ``x1 y1 unc1 x2 y2 unc2`` (:numref:`txt_format`), where the
uncertainty is the per-match ``sigma``.

.. _sparse_disp_geopackage:

Matches as a GeoPackage
^^^^^^^^^^^^^^^^^^^^^^^

The option ``--match-points-geopackage`` writes the matches to a GeoPackage
(``.gpkg``) of projected points, with fields modeled on :ref:`image_align`
(:numref:`image_align_match_points`).

The fields are an integer ``id``, then ``ref_x``, ``ref_y`` (reference point
projected coordinates), ``src_x``, ``src_y`` (corresponding source point
projected coordinates), ``dx``, ``dy`` (source minus reference offsets), the
pixel columns and rows (``ref_col``, ``ref_row``, ``src_col``, ``src_row``), the
``metric`` field (the value of the chosen ``--metric``, see
:numref:`sparse_disp_uncertainty`), and the correlation peak value as
``quality``.

Here, the reference is the first (template) image and the source is the second
(search) image.

As in :ref:`image_align`, the source point in the GeoPackage is reprojected into
the reference projection, so ``dx``, ``dy`` and the point geometry (the source
location) are all in the reference frame. This file can be inspected or
converted with ``ogrinfo`` and ``ogr2ogr``.

.. _sparse_disp_uncertainty:

Match localization uncertainty
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

With ``--subpixel-mode 20``, the parabola fit to the correlation peak also yields a
per-match localization uncertainty ``sigma``, in pixels. It is written to the
``scale`` field of the ``.match`` file (the field :ref:`bundle_adjust` reads as
the per-pixel sigma) and to the ``metric`` field of the GeoPackage. The correlation
peak value, a match-quality score, is written to the ``interest`` and ``quality``
fields, respectively. Two ways of computing ``sigma`` are available, selected with
``--metric``:

- ``parabola_curvature``: ``sigma = sqrt(1/k_x + 1/k_y)``. Here ``k_x`` and
  ``k_y`` are the sharpness (curvature) of the correlation peak along the two
  image axes. Each is the discrete second derivative at the peak,
  ``k = 2*C - C(-1) - C(+1)``. Here ``C`` is the peak value. ``C(-1)`` and
  ``C(+1)`` are the correlation one pixel to each side along that axis. A sharp,
  well-defined peak gives a large ``k`` and a small ``sigma``. A flat peak gives
  a small ``k`` and a large ``sigma``. This uses the peak geometry only.

- ``cramer_rao``: ``sigma = sqrt((1-C) * (1/k_x + 1/k_y))``, where ``C`` is the
  correlation peak value. This is the Cramer-Rao estimate for locating the vertex
  of a noisy parabola :cite:`robinson2004fundamental,rao1945information`. The
  parabola variance ``1/k_x + 1/k_y`` is scaled by the residual ``1-C``, the
  unexplained mismatch. This reduces the weight of low-correlation matches. A
  match that is locally sharp but agrees poorly between the images still gets a
  larger ``sigma``.

Both are uncalibrated localization proxies, useful for *ranking* match reliability
rather than as absolute error bars (the same caveat as the detector scale used for
sparse interest points in :ref:`image_align`). A sharper, higher-correlation peak
corresponds to a more unique, better-pinned match.

The two measures were evaluated on a well-textured Mars CTX pair and on a
cross-modal desert pair (airborne lidar intensity versus NAIP imagery), the
latter containing both textured vegetation and smooth, textureless sand. On the
uniformly textured CTX pair the two measures agree and vary little, as every
match is about equally good.

On the desert pair both correctly flag the textureless areas (smooth sand,
roads) with a large ``sigma`` and the textured areas (shrubs, washes) with a
small one. The Cramer-Rao measure has roughly twice the dynamic range and tracks
the local image texture more closely, since it also accounts for the lower
correlation over textureless ground.

The Cramer-Rao measure is the default, as it is the more sensitive of the two.

The same two estimators are available densely, per pixel, from the ``--metric``
option of :ref:`corr_eval`, applied to a dense disparity rather than to these
sparse matches. These programs give very similar results when the sparse grid is
fine enough and the dense ``corr_eval`` output image is sampled at the same grid
points.

.. _sparse_disp_quality_metrics:

Other quality metrics
^^^^^^^^^^^^^^^^^^^^^

Two further ``--metric`` values measure match quality from the whole correlation
surface, rather than from the peak curvature alone. These are not localization
uncertainties. They need the full correlation surface. So they are available only
in ``sparse_disp``. They are not in the dense :ref:`corr_eval`, which samples the
correlation only at the disparity.

The first is ``peak_ratio``. It is the highest competing correlation peak divided
by the main peak value. The competing peak is the largest value outside a small
neighborhood of the main peak. A small value means a unique match. A large value
means a near-tie with another location. That happens with repetitive texture or an
ambiguous match. This is the correlation-surface analog of the ratio test of Lowe
(2004).

The second is ``snr``. It is a signal-to-noise ratio of the correlation peak. It
measures how far the peak rises above the background level of the surface. A large
value means a sharp, isolated peak well above the noise. A small value means the
peak barely stands out, so the match is unreliable.

It is important to note that the COSI-Corr correlator reports a similar quantity
to ``snr`` as implemented here. The natural definition is the peak minus the
mean background, divided by the peak. That is ``(Cmax - mean_background) /
Cmax``. When applied to the normalized cross-correlation image, that definition
saturates near one. The reason is that the mean background is close to zero.
Then the ratio is close to ``Cmax / Cmax``, which is one almost everywhere. It
carries little information.

The definition of ``snr`` implemented here divides by the standard deviation of
the background instead. That is ``(Cmax - mean_background) / std_background``.
This is the peak height in units of the background noise. It has a useful range.
It discriminates well between sharp and ambiguous matches.

These were tested on a desert data pair. All four metrics broadly agree on which
matches are reliable.

Note that for ``parabola_curvature``, ``cramer_rao``, and ``peak_ratio`` a small
value suggests a more reliable match. The opposite is the case with
``snr``.

The ``peak_ratio`` and ``snr`` metrics are *not* localization sigmas. Their
value in the ``.match`` ``scale`` field is not meaningful to
:ref:`bundle_adjust`.

Command-line options
~~~~~~~~~~~~~~~~~~~~

-x, --xsearch <integer (default: 968)>
    Initial x search range, in pixels.

-y, --ysearch <integer (default: 968)>
    Initial y search range, in pixels.

-t, --template <integer (default: 56)>
    Template size, in pixels.

-c, --coarse <integer>
    Initial search-point spacing, in pixels.

-f, --fine <integer (default: 64)>
    Final search-point spacing, in pixels.

-r, --refine_tol <integer (default: 8)>
    Pixel range tolerance for refinement.

-d, --output_dec_scale <integer (default: 8)>
    If set, also output a second copy of the offsets scaled by this amount.

-p, --output_pad <integer (default: 2)>
    Pad the output search range by this amount.

-s, --sigma_t_min <float (default: 0)>
    Matches are not computed if the standard deviation of the template is below
    this value.

-R, --R_lim_min <float (default: 32)>
    Lower bound on the minimum-neighbor-disparity parameter, used to reject
    points whose neighbors have too large a disparity range.

-l, --R_lim_max <float (default: 128)>
    Upper bound on the minimum-neighbor-disparity parameter.

-m, --mask_file <string>
    A GeoTIFF mask to reject template points that should not be searched
    (1 = search, 0 = skip).

-M, --Max_disp_range <float (default: 64)>
    Limit the unscaled output disparity range to this value.

-P, --processes <integer (default: number of CPUs)>
    The number of processes to use.

--subpixel-mode <integer (default: 0)>
    Sub-pixel refinement of the correlation peak. 0 = none, the peak stays at the
    integer location (as used for the low-resolution seed). 20 = a parabola along
    each axis. 21 = as 20, then a Lucas-Kanade refinement of the shift. 22 = as
    21, with an affine template. 23 = as 20, then phase correlation with the
    subspace method. 24 = as 20, then phase correlation with the upsampled DFT.
    See :numref:`sparse_disp_subpixel`.

--left-right-tol <float (default: -1)>
    If positive, match each found location in the second image back to the first,
    and keep the match only if the two offsets agree within this many pixels. See
    :numref:`sparse_disp_subpixel`.

--cost-mode <string (default: ncc)>
    The cost function for template matching, as a number or a name. 2 or
    ``ncc`` = normalized cross-correlation of the filtered images. 5 or
    ``hopc`` = normalized cross-correlation of histograms of the orientation of
    phase congruency, for images from different sensors. See
    :numref:`sparse_disp_cost_mode`.

--metric <string (default: cramer_rao)>
    The per-match quality metric, written with a nonzero ``--subpixel-mode``
    (see :numref:`sparse_disp_uncertainty` and
    :numref:`sparse_disp_quality_metrics`). ``parabola_curvature`` =
    ``sigma = 1/sqrt(k)``, from the parabola curvature ``k`` (small = good).
    ``cramer_rao`` = ``sigma = sqrt((1-C)/k)``, which also gives less weight to
    low-correlation matches (small = good). The same two are in :ref:`corr_eval`.
    ``peak_ratio`` = highest competing peak over the main peak, a uniqueness test
    (small = good). ``snr`` = peak height above the mean background in background
    standard deviations (large = good). ``peak_ratio`` and ``snr`` are
    for ``sparse_disp`` only.

--save-match-file
    In addition to the disparity, write the matches to an ASP ``.match`` file, in
    full-resolution left and right pixel coordinates. The name is formed
    automatically from the output prefix and the input image names. Intended for
    standalone use to produce sparse sub-pixel matches (see ``--subpixel-mode``
    and ``--coarse`` / ``--fine``).

--matches-as-txt
    With ``--save-match-file``, write the matches as a plain text file
    (:numref:`txt_match`), with the format ``x1 y1 unc1 x2 y2 unc2``
    (:numref:`txt_format`), instead of a binary ``.match`` file. The name is the
    same but ends in ``.txt``. The uncertainty is the per-match ``sigma`` (see
    ``--metric``).

--median-test <float (default: -1)>
    If positive, remove the matches that fail the normalized median test, with
    this threshold. 2 is typical. See :numref:`sparse_disp_subpixel`.

--max-offset-from-median <float (default: -1)>
    If positive, remove the matches whose offset differs from the median offset
    by more than this many pixels.

--match-points-geopackage <string>
    In addition to the disparity, write the matches to this GeoPackage (``.gpkg``)
    file, as projected points. See :numref:`sparse_disp_geopackage` for the
    format.

--no_epipolar_fltr
    Disable filtering of disparities by distance from the epipolar vector.

-e, --epipolar_axis <integer>
    The axis that is epipolar (0 = x, 1 = y).

-n, --nodata-value <integer>
    The no-data value. Pixels at or below this value are not used.

-w, --fill-dist <float (default: 1000)>
    Fill gaps of this size or larger with smoothed values.

-D, --Debug
    Output debugging information and a text file of correlation-estimate points.
