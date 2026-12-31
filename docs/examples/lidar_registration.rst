.. _lidar_registration:

Registering satellite images to a lidar reference
-------------------------------------------------

This example shows how to register satellite images with RPC cameras
(:numref:`rpc`) to an airborne lidar survey, which consists of a dense 3D point
cloud with an intensity value for each point. This is done with ground control
points (GCP), made automatically from matches between the camera images and the
lidar intensity image. The images can be registered to the lidar individually
or jointly.

The data are 47 overlapping near-nadir images of the same city, taken over a
year, with a ground sample distance (GSD) of about 3 m. The lidar point cloud
was gridded at 1 m into a DSM and an intensity image.

With the vendor RPC cameras, the images are 0.65 - 2.2 m away from the lidar
in the ground plane, with a median of 1.7 m. After registering each image
individually, the median offset against the lidar goes down to 0.04 m, and
after registering them jointly it is 0.18 m. A smooth distortion of 1 - 2 m
inside each image remains, which a rigid camera motion cannot remove.

This expects the ASP build of 2026-12-25 or later (:numref:`release`).

Preparing the reference
~~~~~~~~~~~~~~~~~~~~~~~

The lidar DSM and intensity image were regridded to 3 m / pixel, close to the
image GSD, with gdalwarp (:numref:`gdal_tools`), such as::

    gdalwarp -ovr NONE -tr 3 3 -r average in.tif out.tif

The option ``-ovr NONE`` makes ``gdalwarp`` read the full-resolution data.
Otherwise it may use the overviews in the files, if present, which are of lower
quality.

Mapprojection
~~~~~~~~~~~~~

Each image is mapprojected onto the lidar DSM with its RPC camera, with
:ref:`mapproject`, on the lidar grid::

    mapproject -t rpc --tr 3                     \
      --t_projwin xmin ymin xmax ymax --gdal-tap \
      lidar_dsm_3m.tif image.tif image_map.tif

The option ``--gdal-tap`` puts the pixels on the same grid as the input lidar.
The registration does not need this, but without it the validation below would
show a half-pixel offset, which comes only from how the two grids are defined.

The file ``image.tif`` has both the image and the RPC camera, which otherwise
would be given as a separate file after the image. The values passed to
``--t_projwin`` are the footprint of the image, in the projection of the DSM.

Matching to the lidar
~~~~~~~~~~~~~~~~~~~~~

The mapprojected image is matched to the lidar intensity image with
:ref:`sparse_disp`::

    sparse_disp image_map.tif lidar_int_3m.tif \
      sd/run -x 64 -y 64                       \
      --coarse 32 --fine 32                    \
      --subpixel-mode 20                       \
      --max-offset-from-median 5               \
      --save-match-file

This writes the match file ``sd/run-image_map__lidar_int_3m.match``.

In the near-infrared band, the lidar intensity looks similar to the image, so
the default normalized cross-correlation works well. If only the DSM is
available, or the reference looks very different from the image, use the
``--cost-mode hopc`` option (:numref:`sparse_disp_cost_mode`).

The option ``--max-offset-from-median`` removes the matches whose offset
differs from the median offset by more than the given number of pixels, here
about 6% of them. The option ``--left-right-tol`` removes another kind of
false match, one that does not return to the same place when matched back from
the second image. It adds 35 - 85% to the run time. The two options can be
used together.

Making GCP
~~~~~~~~~~

The matches are turned into GCP with :ref:`gcp_gen`. Each GCP gets its
position from the lidar intensity image, its height from the DSM, and its pixel
from the raw image::

    gcp_gen                                             \
      --camera-image image.tif                          \
      --mapproj-image image_map.tif                     \
      --ortho-image lidar_int_3m.tif                    \
      --dem lidar_dsm_3m.tif                            \
      --match-file sd/run-image_map__lidar_int_3m.match \
      --gcp-sigma 1.0                                   \
      --output-prefix gcp/run                           \
      --output-gcp image.gcp

This produces tens of thousands of GCP per image. Inspect them with
:ref:`stereo_gui` (:numref:`stereo_gui_vwip_gcp`).

Single image registration
~~~~~~~~~~~~~~~~~~~~~~~~~

With the GCP made above, the camera of each image is adjusted on its own::

    bundle_adjust -t rpc image.tif image.gcp \
      --fix-gcp-xyz --num-iterations 100     \
      -o ba/run

Then the image is mapprojected again with the adjusted camera::

    mapproject -t rpc --tr 3                     \
      --t_projwin xmin ymin xmax ymax --gdal-tap \
      --bundle-adjust-prefix ba/run              \
      lidar_dsm_3m.tif image.tif image_map_ba.tif

Validation
^^^^^^^^^^

The lidar intensity is first cropped to the footprint of the mapprojected
image, so that both are on the same grid::

    gdal_translate -projwin xmin ymax xmax ymin \
      lidar_int_3m.tif lidar_int_crop.tif

The mapprojected image, before and after the adjustment, is matched to the
cropped lidar intensity, with the matches saved as text::

    sparse_disp image_map_ba.tif lidar_int_crop.tif \
      ev/run -x 16 -y 16                            \
      --coarse 32 --fine 32                         \
      --subpixel-mode 20                            \
      --save-match-file --matches-as-txt

Each line of the text file has ``x1 y1 sigma1 x2 y2 sigma2``. The offset of a
match is ``(x2 - x1, y2 - y1)``, in pixels, as the two images are on the same
grid. The median of the offsets is the remaining shift of the image, and their
normalized median absolute deviation (NMAD) is the spread.

For a dense map of the offsets, the two images can also be correlated at each
pixel, with :ref:`parallel_stereo` used as a plain correlator
(:numref:`correlator-mode`)::

    parallel_stereo --correlator-mode        \
      --stereo-algorithm asp_mgm             \
      --subpixel-mode 2                      \
      --corr-seed-mode 0                     \
      --corr-search -8 -8 8 8                \
      --individually-normalize               \
      image_map_ba.tif lidar_int_crop.tif    \
      dense/run

    disparitydebug --raw dense/run-F.tif

This writes the horizontal and vertical components of the offset as
``dense/run-F-H.tif`` and ``dense/run-F-V.tif``. Subpixel mode 9 is several
times faster, but its subpixel values cluster around two values, so it is good
for maps only. Use the sparse matches for the numbers.

.. figure:: ../images/lidar_registration_dense.png
   :name: lidar_registration_dense

   Offset of one of the 47 images to the lidar, in meters, from the dense
   correlation, shown as medians of 64 x 64 pixel blocks. Top: before the
   adjustment. Bottom: after. Left: the horizontal component (positive east).
   Right: the vertical component (positive south). Before, the medians are
   -1.40 m and -1.62 m, with an NMAD of 1.69 m and 1.80 m. After, the medians
   are -0.02 m and -0.07 m, with an NMAD of 1.46 m and 1.66 m.

For the 47 images, each registered separately, the median offset to the lidar
(the length of the median match offset) goes from 1.69 m to 0.04 m, with a
90th percentile of 0.08 m. The spread of the offsets within each image goes
down only a little, from an NMAD of about 1.1 - 1.4 m to 0.9 - 1.3 m. It comes
from a smooth pattern of 1 - 2 m inside each image, which a rigid camera
motion cannot remove (:numref:`lidar_registration_dense`).

The adjustment can move the camera far, by a median of 100 m here and up to
950 m, with a matching change in pointing. That keeps the bulk of the image in
place, but moves ground at other heights. In one image, ground 300 - 600 m
above the city moved by 1 - 2 m. The option ``--camera-position-uncertainty
3,3`` of ``bundle_adjust`` (:numref:`ba_cam_constraints`) kept the camera
within 20 m and removed most of that, at the cost of a slightly larger spread
elsewhere.

Joint registration
~~~~~~~~~~~~~~~~~~

The images are then adjusted together, with tie points between them and a DEM
constraint to keep the heights in place. The process is similar: the GCP of
each image are made as above, then tie points are found between the images,
then all images are adjusted at once.

Tie points
^^^^^^^^^^

The tie points are found with :ref:`parallel_bundle_adjust` on the
mapprojected images (:numref:`mapip`), which makes matching easier for images
taken on different dates::

    parallel_bundle_adjust -t rpc                  \
      --image-list images.txt                      \
      --camera-list images.txt                     \
      --mapprojected-data-list map_images.txt      \
      --auto-overlap-params "lidar_dsm_3m.tif 15"  \
      --ip-per-tile 300 --matches-per-tile 100     \
      --ip-detect-method 0                         \
      --heights-from-dem lidar_dsm_3m.tif          \
      --heights-from-dem-uncertainty 2.0           \
      --num-iterations 100                         \
      -o ba_tie/run

Only the match files of this run are used later.

The joint adjustment
^^^^^^^^^^^^^^^^^^^^

All the GCP of every image are used::

    bundle_adjust -t rpc                           \
      --image-list images.txt                      \
      --camera-list images.txt                     \
      image1.gcp image2.gcp ... --fix-gcp-xyz      \
      --max-gcp-to-tri-points-ratio 1              \
      --match-files-prefix ba_tie/run              \
      --heights-from-dem lidar_dsm_3m.tif          \
      --heights-from-dem-uncertainty 10            \
      --num-iterations 100                         \
      -o ba_all/run

The option ``--max-gcp-to-tri-points-ratio 1`` keeps a random subset of at most
as many GCP as tie points, so the GCP do not dominate (:numref:`gcp_vs_tri`).

Validation
^^^^^^^^^^

Each image is mapprojected with its adjusted camera and matched to the lidar as
above. The agreement between images is measured the same way, by matching the
mapprojected images of each overlapping pair to each other, on their overlap.

=========================  ================  ==================
Cameras                    Offset to lidar   Image to image
=========================  ================  ==================
Vendor RPC                 1.69 m            1.17 m
Joint adjustment           0.18 m            0.76 m
=========================  ================  ==================

The values are medians over the 47 images, and over the 1023 overlapping pairs
with enough matches.

The joint adjustment brings the images within 0.18 m of the lidar, a little
more than one at a time (0.04 m), as the tie points also pull the images
toward each other. The images agree to about 0.8 m with each other at best, as
a rigid camera motion cannot remove the small distortion inside each image.

See also
~~~~~~~~

- The GCP tools :ref:`gcp_gen` and :ref:`dem2gcp`.
- How GCP and other constraints interact in bundle adjustment
  (:numref:`ba_gcp_balance`).
- The CaSSIS example, which also balances GCP against a DEM constraint
  (:numref:`cassis_ba`).
