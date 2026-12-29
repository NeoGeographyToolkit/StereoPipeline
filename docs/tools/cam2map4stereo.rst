.. _cam2map4stereo.py:

cam2map4stereo.py
-----------------

This program mapprojects a pair of ISIS cube images with the ISIS
`cam2map <https://isis.astrogeology.usgs.gov/Application/presentation/Tabbed/cam2map/cam2map.html>`_
program onto the same map grid, in preparation for stereo. It is the ISIS-based
counterpart of ASP's ``mapproject`` (:numref:`mapproject`).

Mapprojection helps with steep terrain and with images taken from very
different perspectives (:numref:`mapproj_with_cam2map`).

Overview
~~~~~~~~

The program takes similar arguments as ``cam2map``, but with two input images.
It runs the ISIS ``camrange`` program on each image, and finds the intersection
of their latitude-longitude ranges and the coarser of their two resolutions.
Then it runs ``cam2map`` on each image with these identical bounds and
resolution.

Producing both images on the same grid at the coarser resolution means that
neither image is upsampled, the files are smaller, and stereo can be run without
further alignment.

Example
~~~~~~~

::

    cam2map4stereo.py left.cub right.cub
    parallel_stereo                \
      --alignment-method none      \
      --stereo-algorithm asp_mgm   \
      left.map.cub right.map.cub   \
      run/run

The outputs are named by replacing everything after the first dot in the
input name with ``.map.cub``, so ``left.cal.cub`` becomes ``left.map.cub``.
See ``--prefix`` and ``--suffix`` for changing this. The program will not
overwrite existing outputs.

The ``parallel_stereo`` program (:numref:`parallel_stereo`) uses the camera
models of the mapprojected cubes directly. The run is followed by ``point2dem``
(:numref:`point2dem`). Complete examples are in :numref:`moc_example` (MOC),
:numref:`ctx_example` (CTX), and :numref:`hirise_example` (HiRISE).

Use the ``--dry-run`` option to print the ``cam2map`` commands without running
them.

Selecting a region
~~~~~~~~~~~~~~~~~~

This program can mapproject only a portion of the images, at a reduced
resolution if desired. Inspect a raw image in ``qview`` after running
``spiceinit`` on it, find the latitude and longitude ranges of interest, and pass
them to the ``--lat`` and ``--lon`` options. Optionally, set ``--resolution``.
Example::

    cam2map4stereo.py left.cub right.cub --lat 34.22:34.30

Limitations
~~~~~~~~~~~

This program uses the ISIS camera models as stored in the cubes. Cameras
refined with ASP's ``bundle_adjust`` (:numref:`bundle_adjust`) cannot be used
here. In that case, and for any non-ISIS camera, mapproject with ``mapproject``
instead (:numref:`mapproj-example`). That program can also mapproject onto a
DEM rather than a datum, which is preferable for rugged terrain.

Command-line options
~~~~~~~~~~~~~~~~~~~~

-h, --help
    Display the help message.

--manual
    Read the manual.

-m, --map <file.map>
    The mapfile to use for ``cam2map``.

-p, --pixres <PIXRES>
    The pixel resolution mode to use for ``cam2map``. Options: CAMERA, MAP,
    MPP, PPD. Default: MPP.

-r, --resolution <RESOLUTION>
    Resolution of the final map for ``cam2map``.

-i, --interp <INTERP>
    Pixel interpolation scheme for ``cam2map``. Options: NN, BI, CC.

-a, --lat <LAT>
    Latitude range for ``cam2map``, where ``LAT`` is of the form
    *min:max*. So to specify a latitude range between -5 and 10
    degrees, it would look like ``--lat=-5:10``.

-o, --lon <LON>
    Longitude range for ``cam2map``, where ``LON`` is of the form
    *min:max*. So to specify a longitude range between 45 and 47
    degrees, it would look like ``--lon=45:47``.

-n, --dry-run
    Make calculations, and print the ``cam2map`` command that would
    be executed, but don't actually run it.

--prefix <path>
    Make all output files use this prefix. Default: no prefix.

-s, --suffix <suffix (default: map)>
    Suffix that gets inserted in the output file names.
