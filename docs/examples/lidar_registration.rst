.. _lidar_registration:

Registering satellite images to a lidar reference
-------------------------------------------------

This example shows how to register satellite images with RPC cameras
(:numref:`rpc`) to an airborne lidar survey, which consists of a dense 3D point
cloud with an intensity value for each point. Ground control points (GCP) are
made from matches between the images and the lidar intensity image.

The images are registered first one at a time, and then all together, with tie
points between them. Three cases are compared: GCP on only one image, versus a
few GCP on each image, versus many GCP on each image.

The data are 47 overlapping near-nadir images of the same city, taken over a
year, with a ground sample distance (GSD) of about 3 m. The lidar point cloud
was gridded at 1 m into a DSM and an intensity image. With the vendor RPC
cameras, the images are 0.65 - 2.2 m away from the lidar in the ground plane,
with a median of 1.7 m.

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

This writes the match file ``sd/run-image_map__lidar_int_3m.match``. The option
``--max-offset-from-median`` removes false matches, here about 6% of them. The
option ``--left-right-tol`` is another way to do that.

In the near-infrared band, the lidar intensity looks similar to the image, so
the default normalized cross-correlation works well. If only the DSM is
available, or the reference looks very different from the image, use the
``--cost-mode hopc`` option (:numref:`sparse_disp_cost_mode`).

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

One image at a time
~~~~~~~~~~~~~~~~~~~

With GCP on every image, each camera is adjusted on its own::

    bundle_adjust -t rpc image.tif image.gcp \
      --fix-gcp-xyz --num-iterations 100     \
      -o ba/run

Then the image is mapprojected again with ``--bundle-adjust-prefix ba/run``.

For the 47 images, this brings the median offset to the lidar from 1.7 m to
under 0.2 m.

Many images together
~~~~~~~~~~~~~~~~~~~~

The images are then adjusted together, with tie points between them and a DEM
constraint to keep the heights in place. This makes the images agree with each
other. Three cases are compared: GCP on every image (all those made above), a
few GCP on each image, and a few GCP on only one image. The last two stand for
the common case where few GCP can be found, for example where the ground changes
a lot.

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
      --heights-from-dem lidar_dsm_3m.tif          \
      --heights-from-dem-uncertainty 2.0           \
      --num-iterations 100                         \
      -o ba_tie/run

Only the match files of this run are used later.

The joint adjustment
^^^^^^^^^^^^^^^^^^^^

With all the GCP of every image::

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

With few GCP, here ``few.gcp`` holds 10 GCP on one of the images, spread over
it::

    bundle_adjust -t rpc                           \
      --image-list images.txt                      \
      --camera-list images.txt                     \
      few.gcp --fix-gcp-xyz                        \
      --match-files-prefix ba_tie/run              \
      --heights-from-dem lidar_dsm_3m.tif          \
      --heights-from-dem-uncertainty 200           \
      --num-iterations 100                         \
      -o ba_few/run

Results
^^^^^^^

The offset of each image to the lidar is the median of its match offsets
(see the evaluation below).

=========================  =============  ===============  ========
Cameras                    Median offset  90th percentile  Max
=========================  =============  ===============  ========
Vendor RPC                 1.69 m         2.01 m           2.17 m
10 GCP on one image        0.98 m         1.70 m           2.65 m
GCP on every image         0.18 m         0.33 m           0.42 m
=========================  =============  ===============  ========

.. figure:: ../images/lidar_registration_offsets.png
   :name: lidar_registration_offsets

   Offset of each of the 47 images to the lidar, in meters, with the vendor
   cameras (gray), with 10 GCP on one image (blue), and with GCP on every image
   (green). The images are sorted by the blue value. The star marks the image
   with the GCP.

The few GCP remove about 40% of the offset. The image with the GCP is itself
still 0.7 m off, as its tie points to the other 46 images outweigh 10 GCP. Of
the other images, some come within 0.5 m of the lidar, and some end up worse
than with the vendor cameras. This run used a GCP pixel sigma of 0.1, and a
pixel sigma of 1 does about the same (see below).

Lessons and limitations
^^^^^^^^^^^^^^^^^^^^^^^

Several settings were tried. Each was scored by how far its cameras land from
those of the joint adjustment with GCP on every image, as a median over each
image and then over all images (:ref:`cam_test`, see below). With tie points
and no GCP, this difference is 0.37 pixels, or 1.1 m.

The ``--heights-from-dem`` constraint (:numref:`heights_from_dem`) ties each
triangulated point, in all three coordinates, to where the rays from the input
cameras meet the DEM. With the input cameras off by 1 - 2 m, all these points
are off by as much horizontally, and the constraint holds the images in place.
With ``--heights-from-dem-uncertainty`` of 10 or 50 m, the 10 GCP made no
difference. With 200 m, the difference went down to 0.30 pixels.

Loosening the DEM constraint further made things worse (0.4 - 0.9 pixels at
1000 m and above, or with no DEM constraint). The heights of the points then
drift, the images see the ground at slightly different angles, and a height
error turns into a horizontal one. The camera centers moved by hundreds of
meters, with rotations that nearly cancel this on the ground. Constraining only
the height to the DEM, with ``--use-lon-lat-height-gcp-error`` (the DEM
uncertainty is then in degrees for latitude and longitude), also made it worse.

Making the GCP pixel sigma smaller did not help. The GCP pixel residuals get the
same robust cost function as the tie points (``--robust-threshold``, applied to
the residual divided by its sigma). With a pixel sigma of 0.1, a GCP residual of
0.6 pixels counts as 6 sigma, and the GCP is treated almost as an outlier.
Raising ``--robust-threshold`` to 2, so that the GCP count more, did not help
either. Five GCP did about as well as ten.

Without ``--heights-from-dem``, the ``--tri-weight`` constraint plays the same
role as the DEM constraint. Its default of 0.1 ties each point to its initial
position with a sigma of the GSD divided by 0.1, here 30 m. Setting it to 0.001,
with no DEM constraint, made things worse (0.48 pixels), for the same reason as
a loose DEM constraint.

Two passes, first with the tie points and GCP only, then adding the DEM
constraint (:numref:`ba_gcp_balance`), did not help here either (0.38 pixels,
and 0.55 pixels with ``--tri-weight 0.001`` in the first pass). That approach
works when the images agree well with each other, but here each image has its
own small distortion, as discussed next.

The main limit is how well the images agree with each other. A correction of
the RPC camera of each image is close to a rigid shift and rotation, and cannot
remove the small distortion inside each image. So overlapping images agree only
to about 0.8 m with each other, with or without GCP. An image with no GCP is
then off by about that much, as it is held in place only by tie points to the
others. The best few-GCP result, 0.30 pixels (0.9 m), is close to this.

In short:

- More GCP give better results. GCP on each image bring each image to within
  about 0.2 m of the lidar (as a median). GCP on one image remove the shift
  common to all images, and the other images stay within about 1 m.
- As a rule of thumb, use at least 5 to 10 GCP spread over each image. This
  count per image was not tested here, as the runs with GCP on every image used
  thousands of them.
- With few GCP and a DEM constraint, use a ``--heights-from-dem-uncertainty``
  of a few hundred meters, not 10 m, and keep the GCP pixel sigma at 1.
- Do not loosen the DEM constraint much further, or remove it, as the heights
  then drift.

Evaluation
~~~~~~~~~~

Each image is mapprojected with the adjusted cameras and matched to the lidar
intensity, as before, but with the matches saved as text::

    sparse_disp image_map_ba.tif lidar_int_3m.tif \
      ev/run -x 16 -y 16                          \
      --coarse 32 --fine 32                       \
      --subpixel-mode 20                          \
      --save-match-file --matches-as-txt

The median of the match offsets is the remaining shift of the image. For the
images without GCP, the joint adjustment with GCP on every image is a good
reference. The camera difference can be measured with :ref:`cam_test`, with no
mapprojection::

    cam_test --image image.tif                 \
      --cam1 image.tif --cam2 image.tif        \
      --session1 rpc --session2 rpc            \
      --cam1-bundle-adjust-prefix ba_all/run   \
      --cam2-bundle-adjust-prefix ba_few/run   \
      --height-above-datum 600                 \
      --sample-rate 200

It prints the median pixel difference between the two cameras over the image.

See also
~~~~~~~~

- The GCP tools :ref:`gcp_gen` and :ref:`dem2gcp`.
- How GCP and other constraints interact in bundle adjustment
  (:numref:`ba_gcp_balance`).
- The CaSSIS example, which also balances GCP against a DEM constraint
  (:numref:`cassis_ba`).

