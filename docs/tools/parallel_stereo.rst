.. _parallel_stereo:

parallel_stereo
---------------

The ``parallel_stereo`` program is the primary tool of the Ames Stereo Pipeline.
It takes a stereo pair of images that overlap with corresponding cameras and
creates an output point cloud image that can be processed into a visualizable
mesh or a DEM using :ref:`point2mesh` and :ref:`point2dem` respectively.

This program can distribute the stereo processing over multiple computing nodes
if invoked with the ``--nodes-list`` option. It uses GNU Parallel to manage the
jobs, a program that is shipped with the Stereo Pipeline. It expects that all
nodes can connect to each other using ssh without password and that they share
the same storage space.

To run stereo on many image pairs at once and mosaic the results, with the load
balanced across all the pairs, use ``multi_stereo`` (:numref:`multi_stereo`),
which is built on top of this program.

See :numref:`tutorial` for more details. Many examples of this
program are in :numref:`examples`.

See :numref:`pbs_slurm` for how to set up this tool for PBS and SLURM systems.

This program operates only on single channel (grayscale) images. Multi-channel
images need to first be converted to grayscale or a single channel should be
extracted with ``gdal_translate`` with the ``-b`` option.

Processes and threads
~~~~~~~~~~~~~~~~~~~~~

It is suggested that after this program is started, one examine how
well it uses the CPUs and memory on all nodes, especially at the
correlation stage (:numref:`entrypoints`). 

One may want to set the ``--processes``, ``--threads-multiprocess``, and
``--threads-singleprocess`` options (:numref:`ps_options`), and also
``--corr-memory-limit-mb`` (:numref:`stereodefault`). 

Make sure that ``--nodes-list`` is set, otherwise only the head node
will be used.

Note that the SGM and MGM algorithms can be quite memory-intensive. For these,
by default, the number of threads is set to 8, and the number of processes is
the number of cores divided by the number of threads, on each node. Otherwise,
the default is to use as many processes as there are cores.

Multiple machines
~~~~~~~~~~~~~~~~~

This program has several stages, described in :numref:`entrypoints`.

When the option ``--nodes-list`` is set, only the correlation, blending,
subpixel refinement, and triangulation stages of ``parallel_stereo`` are spread
over multiple machines, with the preprocessing and filtering stages using just
one node, as they require global knowledge of the data. In addition, not all
stages of stereo benefit equally from parallelization. Most likely to gain are
stages 1 and 3 (correlation and refinement) which are the most computationally
expensive.

.. _ps_mapproject:

Mapprojecting the input images
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Mapprojecting the input images onto a DEM before stereo can greatly improve the
results for images with large convergence angle or steep terrain
(:numref:`mapproj-example`). Normally this is done by running :ref:`mapproject`
on each image by hand, taking care that both images share the same projection
and grid size, then passing the mapprojected images and the DEM to
``parallel_stereo``.

With the ``--mapproject`` option, raw (not mapprojected) images can be passed in
directly, and ``parallel_stereo`` will mapproject them first, with a consistent
projection, grid size, and bounding box for both. The DEM is set with
``--dem``. Example::

    parallel_stereo               \
      --stereo-algorithm asp_mgm  \
      --nodes-list machines.txt   \
      --mapproject                \
      --dem input_dem.tif         \
      left.cub right.cub          \
      left.json right.json        \
      run/run

For images with the cameras embedded (such as ISIS .cub files), the cameras can
be omitted.

The projection is auto-determined from the DEM and the left image
(:numref:`mapproj_auto_proj`). The grid size (GSD) is the minimum of those
estimated from the two images, so the finer of the two. The mapprojection region
is the intersection of the ground footprints of the two images. Any of these can
be explicitly set with ``--t_srs``, ``--tr``, and ``--t_projwin``
(:numref:`ps_options`).

The mapprojection is distributed over the same ``--nodes-list`` as the stereo
run. The mapprojected images are saved as ``<output prefix>-left_map.tif`` and
``<output prefix>-right_map.tif``, and the DEM is then used as the stereo seed
surface, as with pre-existing mapprojected images. These images are reused if
the run is resumed with ``--entry-point 1`` or higher.

To distribute every stage of a single stereo pair, including the serial ones,
over many nodes, see ``stereo_dist`` (:numref:`stereo_dist`), which has the same
``--mapproject`` option.

.. _ps_point2dem:

Creating a DEM
~~~~~~~~~~~~~~

By default ``parallel_stereo`` stops at the point cloud (``<output
prefix>-PC.tif``), and the user runs :ref:`point2dem` to make a DEM. With
``--point2dem-options``, ``parallel_stereo`` runs ``point2dem`` itself at the end
of the run, so a single command goes from raw images to a finished DEM::

    parallel_stereo                 \
      --stereo-algorithm asp_mgm    \
      --mapproject                  \
      --dem input_dem.tif           \
      --point2dem-options           \
        "--orthoimage --errorimage" \
      left.cub right.cub            \
      run/run

The option value is passed to ``point2dem`` as is. It may be empty, in which case
the ``point2dem`` defaults are used. The grid size and projection are
auto-determined unless ``--tr`` or ``--t_srs`` are set in this string.

A value that contains spaces, such as a PROJ string for ``--t_srs``, must be in
single quotes, for example ``--t_srs '+proj=stere +lat_0=-90'``, so it stays one
token.

Here ``--orthoimage`` must be passed with no value, unlike in :ref:`point2dem`
where it takes a texture image. The run's ``L.tif`` is used as the texture
automatically, as with :ref:`stereo_dist`. Pass ``--errorimage`` for the
triangulation error. Outlier filtering options can be passed here as well
(:numref:`point2dem`).

This tool does not fill holes in the DEM. Filling gaps invents terrain where
stereo found none, so it is left as a deliberate, separate choice with
``dem_mosaic --hole-fill-length`` (:numref:`dem_mosaic`).

Output files
~~~~~~~~~~~~

This tool will create a set of output files (:numref:`outputfiles`). Internally
some of them will be GDAL VRT files, that is, plain text virtual mosaics of
files created by individual processes, with the actual files in subdirectories.
ASP and GDAL tools are able to use these virtual files in the same way as
regular binary TIF files. 

The files in subdirectories are combined into a single file at the end of the
run, and the subdirectories are deleted (option ``--keep-only``).

.. _ps_tiling:

Tiling
~~~~~~

The input images are divided into tiles, that are processed in parallel. For
many algorithms, each tile is padded. Then, the produced disparities overlap and
are blended.

The size of the tiles can be set with the ``--job-size-w`` and ``--job-size-h``
options. The default is 2048 x 2048 pixels, unless local alignment
(:numref:`stereo_alg_overview`) or an external algorithm
(:numref:`stereo_algos_full`) is used, in which case it is 512 x 512 pixels
(these work better with smaller tiles).

The size of the padding is set with ``--sgm-collar-size``. The default is 0
for the ``asp_bm`` algorithm, 256 for ``asp_sgm``/``asp_mgm``, and 128
with local alignment or an external algorithm.

The padding can be increased if artifacts at tile boundary are noticed.
See :numref:`debug_tiles` for how to use the tile shapefile to investigate tile
failures.

Resuming a run
~~~~~~~~~~~~~~

All the intermediate results produced by ``parallel_stereo``, up to but not
including triangulation, can be reused if only the cameras or camera adjustments
change (for example, if the cameras got moved, per :numref:`ba_pc_align`). 

An example is given in :numref:`mapproj_reuse`. Another one is in
:numref:`bathy_reuse_run` (in the context of stereo with shallow water).

If the program failed during correlation, such as because of
insufficient memory, it can be told to resume without recomputing the
existing good partial results with the option ``--resume-at-corr``.

If specific tiles fail or produce gaps in the output DEM, see
:numref:`debug_tiles` for how to locate and debug them using the tile shapefile.

.. _entrypoints:

Processing stages
~~~~~~~~~~~~~~~~~

The ``parallel_stereo`` tool is written in Python, and invokes separate C++
executables for various steps in processing. 

These C++ executables have their own command-line options
(:numref:`stereodefault`). Those options can be passed to ``parallel_stereo``
which will in turn pass them on as needed. By invoking each executable with no
options, it will display the list of options it accepts.

The steps run by ``parallel_stereo`` are as follows. The ``--entry-point`` and
``--stop-point`` options can be used to run only a portion of these steps. The
program will stop *before* the stage indicated by ``--stop-point``. 

Step 0 (Preprocessing)
    Runs ``stereo_pprc``. Normalizes the two images and aligns them by
    locating interest points and matching them in both images. The
    program is designed to reject outlier interest points. This stage
    writes out the pre-aligned images and the image masks. It also 
    computes the convergence angle for this stereo pair (for
    non-mapprojected images and with alignment method ``homography``,
    ``affineepipolar``, or ``local_epipolar``).

Step 1 (Stereo correlation)
    Runs ``stereo_corr``. Performs correlation using various
    algorithms which can be specified via ``--stereo-algorithm``.
    It writes a disparity map ending in ``D.tif``.

Step 2 (Blend)
    Runs ``stereo_blend``. Blend the borders of adjacent disparity map
    tiles obtained during stereo correlation. Needed for all stereo
    algorithms except the classical ``ASP_BM`` when run without local
    epipolar alignment. The result is the file ending in ``B.tif``.

Step 3 (Sub-pixel refinement)
    Runs ``stereo_rfne``. Performs sub-pixel correlation that refines
    the disparity map. Note that all stereo algorithms except
    ``ASP_BM`` already do their own refinement at step 1, however
    further refinement can happen at this step if the
    ``--subpixel-mode`` option is set. This produces a file ending in
    ``RD.tif``.

Step 4 (Outlier rejection)
    Runs ``stereo_fltr``. Performs filtering of the disparity map and
    (optionally) fills in holes using an inpainting algorithm. It creates
    ``F.tif``. Also computes ``GoodPixelMap.tif``.

Step 5 (Triangulation)
    Runs ``stereo_tri``. Generates a 3D triangulated point cloud from
    the disparity map by intersecting rays traced from the cameras.
    The output filename ends in ``PC.tif``.
    
Step 6 (Cleanup)
    If the run was successful, the data from run subdirectories are combined
    and the subdirectories are removed. See ``--keep-only``.

    To run only this step for an existing run, repeat the command with
    ``--entry-point 6``. This removes the subdirectories listed in
    ``<output-prefix>-dirList.txt``.

    After this step, a run that needs blending cannot be restarted at step 2
    or 3, as the per-tile files these use are gone. Restart it at step 1, or
    at step 4 or later.

This is followed usually by DEM creation with :ref:`point2dem`, which is not
part of this program.

Usage
~~~~~

::

    parallel_stereo [options] <images> [<cameras>] <output_prefix>

.. _ps_options:

Command-line options
~~~~~~~~~~~~~~~~~~~~

--nodes-list <filename>
    The list of computing nodes, one per line. If not provided, run
    on the local machine. Alternatively, specify the full ssh command
    for each node, including the port, so one command per line.
    See examples for PBS and SLURM in :numref:`pbs_slurm`.

-t, --session-type <string>
    Select the stereo session type to use for processing. Usually the
    program can select this automatically by the file extension except
    for XML cameras (if it has both DG and RPC models). Options and when to use:
    
    - nadirpinhole -- for satellites/aircraft with pinhole cameras
      (:numref:`skysat`, :numref:`sfmicebridge`). This is equivalent to using
      ``pinhole`` and setting ``--datum``. The datum will be auto-guessed with
      ``nadirpinhole`` based on the camera center coordinates, if not set (only
      for Earth, Moon, and Mars).
    - pinhole      -- ground-level cameras, not assuming a datum
      (:numref:`mer-example`). A datum can be set, however, with ``--datum``.
    - isis         -- with planetary images stored in .cub files
      (:numref:`moc_tutorial`)
    - dg           -- with Maxar / DigitalGlobe exact linescan cameras
      (:numref:`dg_tutorial`), which are implemented as CSM (:numref:`dg_csm`)
    - rpc          -- with any RPC cameras (:numref:`rpc`)
    - spot         -- SPOT 1-7 exact linescan camera, starting with build
      2026-08-15 (:numref:`spot14`, :numref:`spot5`, :numref:`spot67`). The
      exact sensor is determined from the DIMAP metadata. The name ``spot5`` is
      also accepted for backward compatibility.
    - aster        -- exact ASTER camera model (:numref:`aster`)
    - perusat      -- PeruSat-1 exact linescan camera model (:numref:`perusat1`)
    - opticalbar   -- Optical Bar cameras (:numref:`kh4`)
    - csm          -- Community Sensor Model (:numref:`csm`)
    - pleiades     -- Pleiades satellites (:numref:`pleiades`)

    The next sessions are for mapprojected images (:numref:`mapproj-example`).
    If ``-t`` is specified as earlier, the sessions will be converted to the
    entities below automatically.

    - pinholemappinhole
    - isismapisis
    - dgmaprpc / dgmapdg
    - rpcmaprpc
    - spot5maprpc
    - spotmapspot
    - astermapaster / astermaprpc
    - opticalbarmapopticalbar
    - csmmapcsm / csmmaprpc
    - pleiadesmappleiades

-e, --entry-point <integer (default: 0)>
    Stereo Pipeline entry point. Start at this stage. See :numref:`entrypoints`.

--stop-point <integer (default: 7)>
    Stereo Pipeline stop point (stop at the stage *right before* this).

--corr-seed-mode <integer (from 0 to 3)>
    Correlation seed strategy (:numref:`corr_section`).

--sparse-disp-options <string (default: "")>
    Options to pass directly to sparse_disp
    (:numref:`sparse_disp`). Use quotes around this string.

--job-size-w <integer (default: auto)>
    Pixel width of input image tile for a single process. See
    :numref:`ps_tiling`.

--job-size-h <integer (default: auto)>
    Pixel height of input image tile for a single process. See
    :numref:`ps_tiling`.

--sgm-collar-size <integer (default: auto)>
    The padding around each tile to process. See :numref:`ps_tiling`.
    
--processes <integer>
    The number of processes to use per node.

--threads-multiprocess <integer>
    The number of threads to use per process when running multiple
    processes, for the correlation, subpixel refinement, and triangulation steps
    (:numref:`entrypoints`).

--threads-singleprocess <integer>
    The number of threads to use when running a single process (for
    the pre-processing and filtering steps, :numref:`entrypoints`).

--resume-at-corr
   Start at the correlation stage and skip recomputing the valid low
   and full-res disparities for that stage. Do not change
   ``--left-image-crop-win``, etc, when running this.

--compute-low-res-disparity-only
   Compute only the low-resolution disparity ``D_sub``
   (:numref:`corr_section`), then stop, without running the
   full-resolution correlation.

--prev-run-prefix
    Start at the triangulation stage while reusing the data from this 
    prefix. The new run can use different cameras, bundle adjustment
    prefix, or bathy planes (if applicable). Do not change crop
    windows, as that would invalidate the run. See
    :numref:`bathy_reuse_run` for an example.

--keep-only <string (default: "all_combined")>
    If set to ``all_combined``, which is the default, at the end of a successful
    run combine the results from subdirectories into ``.tif`` files with the
    given output prefix, and delete the subdirectories. If set to ``essential``,
    keep only ``PC.tif`` and the files needed to recreate it (those ending with
    ``L.txt``, ``R.txt``, ``-L.tif``, ``-F.tif``). If set to
    ``unchanged``, keep the run directory as it is. For fine-grained control,
    specify a quoted list of suffixes of files to keep, such as 
    ``"L.txt R.txt .match -L.tif -PC.tif"``.

--skip-tile-logs
    Do not write the log and resource usage files for each tile
    (:numref:`outputfiles`). The logs for the stages that are not split into
    tiles are still written.
                                      
--verbose
    Display the commands being executed.

--dry-run
    Do not launch the jobs, only print the commands that should be
    run.

--ssh <filename>
    Specify the path to an alternate version of the ssh tool to use.

--parallel-options <string (default: "--sshdelay 0.2")>
    Options to pass directly to GNU Parallel.

--cache-size-mb <integer (default = 1024)>
    Set the system cache size, in MB.

--tile-size <integer (default: 256 256)>
    The block size used by GDAL when writing the output images, for
    multi-threaded processing. This is an internal parameter and is not the
    tile into which the input images are split for parallel processing. To
    control the latter, use ``--job-size-w`` and ``--job-size-h``
    (:numref:`ps_tiling`).

--no-bigtiff
    Tell GDAL to not create BigTiff files.

--tif-compress <None|LZW|Deflate|Packbits (default: LZW)>
    TIFF compression method.

-v, --version
    Display the version of software.

-h, --help
    Display this help message.

Mapprojection options
^^^^^^^^^^^^^^^^^^^^^

These apply when mapprojecting the raw input images before stereo
(:numref:`ps_mapproject`).

--mapproject
    Mapproject the raw (not mapprojected) input images onto the DEM (option
    ``--dem``) before running stereo, with a consistent projection, grid size,
    and bounding box for both images.

--dem <string (default: "")>
    The DEM to mapproject onto, when ``--mapproject`` is set, and to use as the
    stereo seed surface. Without ``--mapproject``, the input images are assumed
    already mapprojected and this is passed to stereo as the mapprojection DEM
    (the same as giving the DEM as the last argument).

--t_srs <string (default: "")>
    Output projection for mapprojection, when ``--mapproject`` is set. A PROJ
    string, EPSG code, or path to a WKT file. Auto-determined from the DEM and
    the left image if not set.

--tr <float (default: auto)>
    Output grid size (ground sample distance) for mapprojection, when
    ``--mapproject`` is set, in units of the projection. Auto-determined as the
    finer of the two images if not set.

--t_projwin <xmin ymin xmax ymax>
    Bounding box for mapprojection in projected coordinates, when
    ``--mapproject`` is set. Auto-determined as the intersection of the two
    image footprints if not set.
