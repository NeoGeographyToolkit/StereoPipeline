.. _chandrayaan1:

Chandrayaan-1 Moon Mineralogy Mapper
------------------------------------

This example shows how to process images from different orbits of the
`Chandrayaan-1 <https://en.wikipedia.org/wiki/Chandrayaan-1>`_ Moon Mineralogy
Mapper (M3) and how to mapproject them onto a lunar DEM.

M3 is a pushbroom imaging spectrometer. In global mode, which covers most of the
Moon, it has 85 bands from 0.46 to 3 microns, 304 samples across the track, and
a ground sample distance of about 140 m from the 100 km orbit. It looks only at
nadir, so it does not acquire stereo, but images from adjacent orbits overlap.

The Chandrayaan-1 Terrain Mapping Camera (TMC) is not supported in ISIS yet (as
of end of 2026). The Chandrayaan-2 cameras are covered in
:numref:`chandrayaan2`.

Software
~~~~~~~~

This needs ASP 3.8.0 or later, installed with conda together with its ISIS
(:numref:`conda_intro`).

Fetching the data
~~~~~~~~~~~~~~~~~

M3 images can be found with the `Orbital Data Explorer
<https://ode.rsl.wustl.edu/moon>`_, searching for the M3 Level 1B radiance
product. This example uses two images from orbits 741 and 1075, which overlap
over the Apollo 15 landing site and Hadley Rille. Each image is a strip spanning
about 60 degrees of latitude, and its radiance file is over 1 GB.

Fetch the label, radiance, timing, and location files::

    base=https://planetarydata.jpl.nasa.gov/img/data/m3
    base=$base/CH1M3_0003/DATA/20081118_20090214
    for p in 200901/L1B/M3G20090109T022525     \
             200902/L1B/M3G20090205T092400; do
      for s in L1B.LBL RDN.HDR RDN.IMG TIM.TAB \
               LOC.HDR LOC.IMG; do
        wget $base/${p}_V03_$s
      done
    done

The ``LOC`` files have the longitude, latitude, and radius of each pixel, as
computed by the M3 team. They are not needed for processing, but are useful
for validation.

Kernels
~~~~~~~

The ISIS ``base`` data area and the Chandrayaan-1 mission data are needed
(:numref:`planetary_images`). Most of the mission data is per-image attitude
(``ck``) and position (``spk``) kernels. Fetch the small directories in full,
and, for ``ck`` and ``spk``, only the index files and the kernels for the images
at hand::

    conf=$ISISROOT/etc/isis/rclone.conf
    rclone --config $conf copy   \
      chandrayaan1_usgs:bandBin/ \
      $ISISDATA/chandrayaan1/bandBin/
    dir=$ISISDATA/chandrayaan1/kernels
    for d in iak fk ik sclk; do
      rclone --config $conf copy      \
        chandrayaan1_usgs:kernels/$d/ \
        $dir/$d/
    done
    for d in ck spk; do
      rclone --config $conf copy        \
        chandrayaan1_usgs:kernels/$d/   \
        $dir/$d/                        \
        --include "kernels.*.db"        \
        --include "M3G20090109T022525*" \
        --include "M3G20090205T092400*"
    done

The frame kernel ``chand1_v001.tf`` is also needed in ``$dir/fk``. As of this
writing, it is not part of the download, but it can be obtained as in `ISIS
issue 6097 <https://github.com/DOI-USGS/ISIS3/issues/6097>`_.

The program ``chan1m32isis`` looks up the spacecraft clock kernel with SpiceQL,
which needs a kernel database. Otherwise it fails with an error mentioning
``SCLK_DATA_TYPE_86``. Build the database for these missions::

    export SPICEROOT=$ISISDATA
    export SPICEQL_CACHE_DIR=$ISISDATA/base
    python -c "import pyspiceql as p; \
      p.create_database(['base', 'chandrayaan1', 'm3'])"

Preparing the data
~~~~~~~~~~~~~~~~~~

Ingest each image, attach the SPICE data, and extract one band for alignment.
Band 46, at 1489 nm, has good contrast and little noise. The images are then
cropped to the region of interest, which here spans latitudes 23.5 to 29
degrees::

    for id in M3G20090109T022525 M3G20090205T092400; do
      chan1m32isis from=${id}_V03_L1B.LBL \
        to=${id}.cub loc=${id}_loc.cub
      spiceinit from=${id}.cub
      cubeatt from=${id}.cub+46 to=${id}_b46.cub
    done

    crop from=M3G20090109T022525_b46.cub \
      to=img1.cub line=97 nlines=1071
    crop from=M3G20090205T092400_b46.cub \
      to=img2.cub line=4884 nlines=1069

The ingested cubes are in the instrument's acquisition order. Unlike the PDS
product, they are not oriented with north up. The line ranges for the crop were
found from the latitude band of the ``_loc.cub`` files.

The ISIS camera model agrees with the M3 team's per-pixel locations to within 20
to 115 m, which is under one pixel.

A CSM model for M3 can be created with ``isd_generate``, but as of ALE 2.0.0 it
does not account for the summing of two detector pixels in global mode, nor the
lens distortion, and it is off by many pixels. So the ISIS cameras are used
below.

Reference DEM
~~~~~~~~~~~~~

Use the global LOLA DEM at 128 pixels per degree that ships with ISIS, cropped to
the area, in a local equirectangular projection::

    proj="+proj=eqc +lat_ts=0 +lat_0=0 +lon_0=0 +x_0=0 +y_0=0"
    proj="$proj +R=1737400 +units=m +no_defs"
    dem=$ISISDATA/base/dems
    dem=$dem/LRO_LOLA_LDEM_global_128ppd_20100915.cub
    gdalwarp                         \
      -t_srs "$proj"                 \
      -te 30323 697441 212265 909706 \
      -tr 118 118                    \
      -r cubicspline                 \
      $dem                           \
      lola.tif

Bundle adjustment
~~~~~~~~~~~~~~~~~

The two orbits disagree with each other by about 3.5 pixels (500 m) over the
overlap.

Run :ref:`bundle_adjust` with the ISIS cameras. Since the images have little
convergence (about 6 degrees), the heights of the triangulated points are
constrained with the DEM (:numref:`heights_from_dem`)::

    bundle_adjust                             \
      img1.cub                                \
      img2.cub                                \
      --ip-per-tile 2000                      \
      --matches-per-tile 500                  \
      --camera-position-uncertainty 2000,2000 \
      --heights-from-dem lola.tif             \
      --heights-from-dem-uncertainty 50       \
      -o ba/run

This finds about 120 matches, and the median reprojection error after
optimization is 0.4 pixels.

Without GCP or alignment to a reference, some horizontal misalignment may
remain, but as can be seen below, the results are in the ballpark.

Mapprojection
~~~~~~~~~~~~~

Mapproject each image onto the DEM with the adjusted cameras::

    for i in 1 2; do
      mapproject                      \
        --tr 140                      \
        --t_srs "$proj"               \
        --bundle-adjust-prefix ba/run \
        lola.tif                      \
        img$i.cub                     \
        img${i}_map.tif
    done

After bundle adjustment, the misregistration between the two mapprojected
images, measured with :ref:`image_align`, went from 3.5 to 0.1 pixels. The
adjustment moved each image by half of that amount, so the average location of
the pair did not change.

.. figure:: ../images/chandrayaan1_m3_mapproj.png
   :name: chandrayaan1_m3_mapproj
   :alt: Two M3 strips mapprojected over the LOLA hillshade

   The two M3 images (band 46) after bundle adjustment, mapprojected over the
   hillshade of the LOLA DEM. The image from orbit 1075 is on top. Hadley Rille
   is at the top center, and the Apennine mountains are on the right.

The full 85-band cube can be mapprojected the same way, as the camera
adjustments found with one band apply to all bands. The ``.adjust`` files are
found by the image name, so the cropped full cube must have the same name as the
single-band one (here, in a different directory). Each output band then has the
same georeference.

Alignment to a reference image
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

To tie the images to another reference, such as the LRO WAC global mosaic, use
:ref:`gcp_gen` with a reference image of similar illumination, as interest point
matching across different illumination is unreliable.
