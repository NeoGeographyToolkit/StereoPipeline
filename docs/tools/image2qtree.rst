.. _image2qtree:

image2qtree
-----------

``image2qtree`` turns a georeferenced image (or images) into a quadtree
with geographical metadata for viewing in Google Earth. See 
:numref:`google_earth_overlays` for usage examples.

The output tiles are 8-bit. Integer images are scaled from the full range of
their type to [0, 255], so an 8-bit image is kept as is. Floating-point images
are normalized to [0, 255], unless ``--pixel-scale`` or ``--pixel-offset`` is
set, when their values are used as they are. Nodata pixels, and pixels with a
zero alpha value, are transparent.

Command-line options for image2qtree:

-o, --output-name <directory-name>
    Specify the base output directory.

--force-datum <NONE|WGS84|LUNAR|MARS|SPHERE>
    Override the input datum.

--datum-radius <float>
    Radius to use with ``--force-datum SPHERE``.

--pixel-scale <factor (default: 1)>
    Scale factor to apply to pixels, after the conversion described above.

--pixel-offset <offset (default: 0)>
    Offset to apply to pixels, after the scale factor.

--normalize
    Normalize input images so that their full dynamic range falls
    in between [0,255]. This is the default for floating-point images,
    unless ``--pixel-scale`` or ``--pixel-offset`` is set.

--nodata <float>
    Set the input nodata value, so that it will be transparent in the
    output.

-m, --mode <KML|NONE (default: KML)>
    Specify the output metadata type.

--file-type <type (default: png)>
    Output file type. Choose ``auto`` to generate jpg images in opaque
    areas and png images where there is transparency.

--module-name <name>
    The module where the output will be placed.

--jpeg-quality <float>
    JPEG quality factor (0.0 to 1.0).

--png-compression <integer>
    PNG compression level (0 to 9).

--tile-size <integer (default: 256)>
    The size of the output tiles, in pixels.

--max-lod-pixels <integer (default: 1024)>
    Max level of detail in pixels, or -1 for none (KML only).

--draw-order-offset <integer (default: 0)>
    Offset for the ``<drawOrder>`` tag for this overlay (KML only).

--multiband
    Composite images using multi-band blending.

--aspect-ratio <integer>
    Pixel aspect ratio (for polar overlays, should be a power of two).

--global-resolution <integer>
    Override the global pixel resolution, should be a power of two.

--north <latitude>
    The northernmost latitude in projection units.

--south <latitude>
    The southernmost latitude in projection units.

--east <longitude>
    The easternmost longitude in projection units.

--west <longitude>
    The westernmost longitude in projection units.

--global
    Override the image size to global (in longitude-latitude).

--projection <type (default: DEFAULT)>
    Projection type. Options: DEFAULT, NONE, SINUSOIDAL, MERCATOR,
    TRANSVERSE_MERCATOR, ORTHOGRAPHIC, STEREOGRAPHIC, LAMBERT_AZIMUTHAL,
    LAMBERT_CONFORMAL_CONIC, UTM, PLATE_CARREE.

--utm-zone <zone>
    Set the zone for ``--projection UTM`` (negative for south).

--proj-lat <latitude>
    The center of projection latitude.

--proj-lon <longitude>
    The center of projection longitude.

--proj-scale <scale>
    The projection scale.

--p1 <latitude>
    First standard parallel for the Lambert Conformal Conic projection.

--p2 <latitude>
    Second standard parallel for the Lambert Conformal Conic projection.

--nudge-x <float>
    Nudge the image, in projected coordinates.

--nudge-y <float>
    Nudge the image, in projected coordinates.

--threads <integer (default: 0)>
    Select the number of threads to use for each process. If 0, use
    the value in ~/.vwrc.

--cache-size-mb <integer (default: 1024)>
    Set the system cache size, in MB, for each process.

-v, --version
    Display the version of software.

-h, --help
    Display this help message.
