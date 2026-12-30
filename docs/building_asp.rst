.. _building_asp:

Building and releasing ASP
==========================

This chapter describes how ASP can be built from source and with conda, how
to build the documentation, and how to prepare a new ASP release. This is
focused towards the developer. Users should read instead the installation guide
in :numref:`installation`.

.. _build_from_source:

Building ASP from source
------------------------

Install dependencies
~~~~~~~~~~~~~~~~~~~~

All dependencies for the *latest development version* of ASP are available as
`binary tarballs
<https://github.com/NeoGeographyToolkit/BinaryBuilder/releases/>`_. Download the
ones for the current platform: ``asp_deps_p1.tar.gz``, also
``asp_deps_p2.tar.gz`` if present, and ``python_isis10.tar.gz``.

Set the parent directory of the conda environments (adjust as needed)::

    envParent=$HOME/miniconda3/envs

Unpack them into conda environments::

    mkdir -p $envParent/asp_deps
    cat asp_deps_p*.tar.gz | tar xzf - -C $envParent/asp_deps
    $envParent/asp_deps/bin/conda-unpack

    mkdir -p $envParent/python_isis10
    tar xzf python_isis10.tar.gz -C $envParent/python_isis10
    $envParent/python_isis10/bin/conda-unpack

These are packed with ``conda-pack``: the build-time prefix is baked into the
binaries and ``conda-unpack`` rewrites it to the final location. Extract each
tarball into its target environment directory and run ``conda-unpack`` there,
rather than extracting elsewhere and moving the files afterward. The
``asp_deps`` environment is split into parts that must be concatenated with
``cat asp_deps_p*.tar.gz``, so extracting a single part alone yields an
incomplete environment.

On macOS ARM64, ``conda-unpack`` invalidates the code signatures, and the system
then stops the binaries from running. Re-sign the libraries and executables in
both environments with ``codesign --force -s -``.

If ``asp_deps_overlay.tar.gz`` is also present, extract it over the
``asp_deps`` environment after ``conda-unpack``::

    tar xzf asp_deps_overlay.tar.gz -C $envParent/asp_deps

It has a few libraries rebuilt after the tarballs were made, and overwrites the
ones there. On macOS ARM64, re-sign those as above.

How these tarballs are made is in :numref:`deps_tarballs`.

Build
~~~~~

Assume that all dependencies, including the development tools, are installed
in the ``asp_deps`` conda environment and the ``PATH`` variable is set up
to use them.

Create a work directory::

    workDir=$HOME/build_asp
    mkdir -p $workDir

Build VisionWorkbench and Stereo Pipeline version <asp version>::

    cd $workDir
    envPath=$HOME/miniconda3/envs/asp_deps
    $envPath/bin/git clone                            \
        git@github.com:visionworkbench/visionworkbench.git
    cd visionworkbench
    # Build a specific version
    git checkout <asp version>
    mkdir -p build
    cd build
    $envPath/bin/cmake ..                             \
      -DASP_DEPS_DIR=$envPath                         \
      -DCMAKE_INSTALL_PREFIX=$workDir/install
    make -j10 && make install

    cd $workDir
    envPath=$HOME/miniconda3/envs/asp_deps
    $envPath/bin/git clone                            \
    git@github.com:NeoGeographyToolkit/StereoPipeline.git
    cd StereoPipeline
    # Build a specific version
    git checkout <asp version>
    mkdir -p build
    cd build
    $envPath/bin/cmake ..                             \
      -DASP_DEPS_DIR=$envPath                         \
      -DCMAKE_INSTALL_PREFIX=$workDir/install         \
      -DVISIONWORKBENCH_INSTALL_DIR=$workDir/install
    make -j10 && make install

Check that the compilers were picked up correctly.

.. _conda_build:

Building ASP and its dependencies with conda
--------------------------------------------

This section is for maintainers who build ASP and its dependencies with conda.
It is suggested to read :numref:`conda_intro` first.

How the dependencies are organized
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Most dependencies of ASP are standard ``conda-forge`` packages. Others are built
from source by the ASP maintainers, as they need fixes or versions that are not
in ``conda-forge``. These include ISIS, ALE, USGSCSM, VisionWorkbench, the
structure-from-motion and meshing libraries, and the stereo correlation plugins.
Each has its own recipe, in a repository named ``<package>-feedstock`` at
https://github.com/NeoGeographyToolkit, and is uploaded to the
``nasa-ames-stereo-pipeline`` conda channel. ASP itself is built last, with the
recipe in ``stereopipeline-feedstock``.

The list of these packages is in the ``meta.yaml`` file of
``stereopipeline-feedstock``. It pins each of them by version and build string,
so that conda does not pick a ``conda-forge`` package of the same name.

The versions of the common dependencies, such as GDAL, PROJ, Boost, Qt, and
OpenCV, follow ISIS. The starting point is the list of dependencies of the
latest ISIS conda package (``usgs-astrogeology`` channel, possibly its ``dev``
label). The dependencies of ASP and of the other packages built here are added
on top, without changing the ISIS versions. This set is checked with a dry-run
solve (``conda create --dry-run``) on all four platforms before any package is
built. Otherwise conda may fail to install the packages together.

The build string has the form ``ngt<asp version>_<platform>_<number>``. A
package uploaded to the channel is never overwritten. To replace one, remove it
and upload a build with a higher number. After a removal, skip a few numbers, as
a cached copy of the removed package may otherwise be picked up.

Ceres must be built with both SuiteSparse and LAPACK, as some ``conda-forge``
builds have neither. OpenCV must have the contrib and nonfree modules, for SURF
interest points. The ``conda-forge`` OpenCV lacks nonfree, so the maintainers
build their own.

.. _packages_to_build:

Building a package
~~~~~~~~~~~~~~~~~~

Create an environment with the build tools::

    conda create -n tools -c conda-forge \
      conda-build anaconda-client
    conda activate tools

Use ``conda-build`` 26 or newer. Two builds running at the same time on one
machine must use separate ``--croot`` directories. On Linux, a recipe must list
``patchelf`` in its build requirements. Conda-build uses it to set the library
search paths of the built programs, and without it the build fails at the
packaging step, after the full compile.

Build a package from its feedstock::

    conda build                     \
      -c nasa-ames-stereo-pipeline  \
      -c conda-forge                \
      --output-folder ~/asp_channel \
      <package>-feedstock/recipe

Build the packages in the order of their dependencies, as each must find in the
channel the ones it needs. For example, ALE comes before USGSCSM and ISIS, and
VisionWorkbench comes before ASP. Build on each platform natively. The Linux
ARM64 packages can be built in a Docker container on an ARM64 Mac. On Linux,
check the glibc version each package needs (:numref:`asp_glibc`).

Before uploading, check that a new environment with the new packages can be
created and that their tools run. The local output folder can serve as a
channel for that, with ``-c file://$HOME/asp_channel``. Then upload each package
to the channel, one file per call::

    anaconda upload -u nasa-ames-stereo-pipeline \
      ~/asp_channel/<platform>/<package file>

A package can then be installed as::

    conda install                  \
      -c nasa-ames-stereo-pipeline \
      -c conda-forge               \
      -n myEnv                     \
      myPackage=myVersion=*myBuild*

Start a partial build string with ``*``, as in ``*ngt3.8.0_*``. Conda 25.1 does
not expand a trailing ``*`` alone on the command line.

To list all packages in the channel, do::

    conda search -c nasa-ames-stereo-pipeline --override-channels

To remove one file of a package from the channel, run::

    anaconda remove -f \
      nasa-ames-stereo-pipeline/myPackage/myVersion/<platform>/<file>

Give the exact file name, one file per call. Never use a pattern, as it can
match the packages of earlier releases, which must be kept.

.. _asp_glibc:

The glibc version on Linux
~~~~~~~~~~~~~~~~~~~~~~~~~~

A Linux program runs only on systems whose C library (glibc) is at least as new
as the one it needs. ASP supports glibc 2.17 and newer. Each conda package
records the glibc version it needs, and conda checks this against the system
before installing it.

The binary tarballs (:numref:`build_binaries`) and the dependency tarballs
(:numref:`deps_tarballs`) are made from conda environments, and these must also
need no newer glibc. On a recent system, conda picks the packages built for its
own glibc, which may be newer. To prevent that, create these environments with::

    export CONDA_OVERRIDE_GLIBC=2.17

The script ``check_env_glibc.py`` in ``.github/workflows`` checks an environment
or an unpacked tarball. It fails if a package requires a newer glibc, or if a
library or program uses a newer one.

On macOS, set ``CONDA_OVERRIDE_OSX=11.0`` for the same reason.

A recipe sets the glibc version with ``{{ stdlib('c') }}``, which puts the
2.17 sysroot in the build environment only. A recipe that lists the compilers
in the host environment must also pin ``sysroot_linux-64 2.17`` (or
``sysroot_linux-aarch64 2.17``) there. Otherwise the programs can need the
newer glibc of the default sysroot.

.. _deps_tarballs:

The dependency tarballs
~~~~~~~~~~~~~~~~~~~~~~~

The tarballs in :numref:`build_from_source` hold the ``asp_deps`` environment,
for building ASP, and the ``python_isis10`` environment
(:numref:`python_isis_env`), packed with ``conda-pack``. The cloud builds use
them as well (:numref:`helper_scripts`).

The ``asp_deps`` environment has the dependencies of ASP, as in the
``meta.yaml`` file of ``stereopipeline-feedstock``, plus the compilers and build
tools. Its files must not be changed after installation, as ``conda-pack`` ships
the files that conda recorded, not the ones on disk. The VisionWorkbench and ASP
files are left out.

The scripts ``save_linux_deps.sh``, ``save_linux_arm_deps.sh``, and
``save_mac_deps.sh`` in ``.github/workflows`` show how these are checked,
packed, split into parts under the GitHub limit of 2 GB, and uploaded. Before
using a new tarball, unpack it in a different location than where it was made,
and check that the tools in it run.

A fix in a few libraries can be shipped without remaking the tarballs, as
``asp_deps_overlay.tar.gz`` next to them, with only the changed files and a list
in ``share/asp_deps_overlay/manifest.txt``. A new overlay replaces the old one,
and the overlay goes away when the tarballs are next remade. ASP builds with or
without it.

.. _helper_scripts:

Helper scripts
~~~~~~~~~~~~~~

The ``.github/workflows`` directory in the ``StereoPipeline`` repository has a
few scripts that show in detail the commands that are run to build ASP daily in
the cloud (macOS Intel, macOS ARM64, and Linux ARM64), and the scripts that make
the dependency tarballs (:numref:`deps_tarballs`).

.. _build_asp_doc:

Building the documentation
~~~~~~~~~~~~~~~~~~~~~~~~~~

The ASP documentation is written in ReStructured Text and is built
with `Sphinx <https://www.sphinx-doc.org>`_ and
`sphinxcontrib-bibtex <https://sphinxcontrib-bibtex.readthedocs.io>`_.

See the `online ASP documentation
<https://stereopipeline.readthedocs.io/en/latest/>`_.

To build the documentation locally, install the required packages, for example::

    conda create -n sphinx -c conda-forge sphinx sphinxcontrib-bibtex
    conda activate sphinx

Note that we used a separate conda environment to minimize the chance
of conflict with other dependencies.

The ``docs`` directory contains the root of the documentation. Running
``make html`` there will create the HTML version of the documentation in the
``_build`` subdirectory.

Building the PDF documentation is no longer supported.

If the documentation builds well locally but fails to update on the web, see the
`cloud build status page
<https://readthedocs.org/projects/stereopipeline/builds/>`_.

.. _asp_release_guide:

Releasing a new version of ASP
------------------------------

This section is for ASP maintainers. The steps are in the order they are done.

Update the version number
~~~~~~~~~~~~~~~~~~~~~~~~~

Inside *both* the VisionWorkbench and ASP repositories, edit
``src/CMakeLists.txt`` and set the new version, which should be the same for
both packages, and in the format ``x.y.z``. If the value there is
``x.y.z-alpha``, which is used to tag a pre-release, remove the ``-alpha`` part.
Increment one of these digits, depending on whether this is a major, minor, or
bugfix release. See https://semver.org for guidance.

Update the documentation
~~~~~~~~~~~~~~~~~~~~~~~~

Search all documentation for the old version numbers for ASP and ISIS and
replace them with the new version numbers. This includes files in the base
directory, not just in ``docs``. In particular, update in
``docs/installation.rst`` the tarball names, the versions of the custom-built
packages, and the conda install command.

The release notes are in ``docs/news.rst`` (the file ``NEWS.rst`` in the base
directory only points to it). This file must have a detailed log of all
changes, especially those that result in changed behavior or options, and it
should be incrementally updated as changes are made during development. Rename
its top section, ``Changes since last release``, to ``RELEASE x.y.z, <Month>
<Day>, <Year>``, as for prior releases. Start it with a short ``Platforms and
dependencies`` list, with the supported platforms, the versions of the major
dependencies (ISIS, ALE, USGSCSM, GDAL, PDAL, Python), and any compatibility
change they bring.

Update the copyright year in the ``README.rst`` and ``docs/conf.py`` files.

Build the documentation (:numref:`build_asp_doc`) and fix any warnings.

Test the release commit
~~~~~~~~~~~~~~~~~~~~~~~

The daily build and test run (:numref:`build_binaries`) must pass on all four
platforms for the commit that will be tagged, in both repositories.

Commit and tag
~~~~~~~~~~~~~~

Commit all changes. Tag the release in *both* the VisionWorkbench and
StereoPipeline repos. Example::

  git tag <asp version>
  git push origin <asp version> # commit to your branch
  git push god    <asp version> # commit to main branch

(Here ``origin`` points to a personal fork and ``god`` points to the
parent repository.)

If more commits were made and it is desired to apply this tag to a different
commit, first remove the existing tag with the commands below. Do this only
before the GitHub release is created (:numref:`zenodo`).

::

  git tag -d <asp version>
  git push origin :refs/tags/<asp version>
  git push god    :refs/tags/<asp version>

Build ASP with conda
~~~~~~~~~~~~~~~~~~~~

In ``visionworkbench-feedstock`` and ``stereopipeline-feedstock``, set the new
version, which is also the tag the source is fetched from, so the tags must be
pushed first. Check that the versions and build strings of the other packages
built by the maintainers, as pinned in these recipes, are the ones in the
channel, on all platforms. Build VisionWorkbench, then ASP
(:numref:`conda_build`). Do not install them in the ``asp_deps`` environment,
which must not have VisionWorkbench or ASP files (:numref:`deps_tarballs`).

Before uploading, install ASP from the local output folder into a new
environment on each platform, and run the test suite (:numref:`asp_tests`)
against it. The full suite is run on at least one platform, and a smaller set of
tests on the others, to catch any library loading or linking problem. Upload
VisionWorkbench and ASP for all platforms only after that.

After the upload, on each platform, install ASP with the exact command in
:numref:`conda_intro`, and check that the tools start, before announcing the
release.

.. _build_binaries:

Building self-contained binaries
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

In addition to creating a conda package, it is also convenient to ship a
zipped package having all ASP tools and needed libraries (this includes the ISIS
libraries but not the ISIS tools).

Such a build is created for each release and also daily. These are posted on the
GitHub release page (:numref:`release`). The tarballs of the daily build made
from the tagged commit can be uploaded to the release, as the version is set in
the source.

ASP uses a custom build system. It can be downloaded with ``git`` from:

    https://github.com/NeoGeographyToolkit/BinaryBuilder

Create a conda environment that has the dependencies for building ASP, as
described in :numref:`build_from_source`. Assume it is called ``asp_deps``. It
has the compilers and the other tools needed (``cmake``, ``pbzip2``,
``parallel``, and on Linux ``chrpath``).

Go to the directory ``BinaryBuilder``, and run::

    /path/to/python3                                \
      ./build.py                                    \
      --cc <path to C compiler>                     \
      --cxx <path to C++ compiler>                  \
      --gfortran <path to Fortran compiler>         \
      --asp-deps-dir $HOME/miniconda3/envs/asp_deps \
      --build-root build_asp                        \
      --skip-tests                                  \
      visionworkbench stereopipeline

This will fetch and build the latest VisionWorkbench and Stereo Pipeline in
``build_asp/build``, and will install them in ``build_asp/install``.

See :numref:`helper_scripts` for scripts illustrating this process.

.. _python_isis_env:

Create a conda environment for the bundled Python
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

ISIS expects a full Python distribution to be shipped. Rather than ship the
entire ``asp_deps`` environment, which is large, we create a small separate
environment with only the modules that ASP's Python tools need, and ship that.
Letting ``conda`` build this self-contained mini environment, which is then
archived with ``conda pack`` and bundled by ``make-dist.py``, is more reliable
than having the packaging script hunt for a standalone Python's dependencies.

The needed modules are ``numpy``, ``scipy``, and ``gdal``. The latter two are
used by ``sparse_disp`` (:numref:`sparse_disp`). Use the same versions as in
``asp_deps``. In particular, ``gdal`` must match, so its Python bindings agree
with the shipped ``gdal`` library. Run, for example::

    conda create -c conda-forge -n python_isis10 \
      python=3.13.18 numpy=2.5.5 scipy=1.18.1 gdal=3.12.2

The ``conda list`` command within the ``asp_deps`` environment shows the
versions to use. Pin only these four packages. On Linux, set
``CONDA_OVERRIDE_GLIBC`` first (:numref:`asp_glibc`). The name of this
environment is historical and is not tied to the ISIS version.

Package the build
~~~~~~~~~~~~~~~~~

Run in ``BinaryBuilder`` the command::

    /path/to/python3                                  \
      ./make-dist.py build_asp/install                \
      --asp-deps-dir $HOME/miniconda3/envs/asp_deps   \
      --python-env $HOME/miniconda3/envs/python_isis10

Building and packaging should be done separately for each platform (Linux
x86_64, Linux ARM64, macOS Intel, macOS ARM64). On Linux, check the glibc
version the tarball needs (:numref:`asp_glibc`).

.. _asp_tests:

Test ASP
~~~~~~~~

The script ``auto_build/launch_master.sh`` in ``BinaryBuilder`` can be invoked
to build and test ASP. This script and also ``auto_build/utils.sh`` need to be
read carefully and some variables adjusted.

The `StereoPipeline test suite
<https://github.com/NeoGeographyToolkit/StereoPipelineTest>`_ is run. It has
comprehensive tests for the ASP tools. It is run with ``pytest``, and a
configuration file sets the location of the ASP tools to test.

This functionality creates the daily builds, which are then
uploaded to the GitHub release page (:numref:`release`).

Push the release to GitHub
~~~~~~~~~~~~~~~~~~~~~~~~~~

Create a release on `GitHub
<https://github.com/NeoGeographyToolkit/StereoPipeline/releases>`_. Use the tag
for the current release. Name it ``Ames Stereo Pipeline <asp version>``. In
the release notes, add a link to the NEWS section for this release
(:numref:`news`) and to the installation page (:numref:`installation`). *Only
after this save the release.*

*Do not delete and recreate the release* (:numref:`zenodo`). It is fine to
upload the binaries after a release is created, and delete and re-upload them.

The GitHub ``gh`` program can be invoked to push the binaries to the release.
Example::

  cd BinaryBuilder/asp_tarballs
  for file in                                                  \
    StereoPipeline-<asp version>-<date>-x86_64-Linux.tar.bz2   \
    StereoPipeline-<asp version>-<date>-aarch64-Linux.tar.bz2  \
    StereoPipeline-<asp version>-<date>-x86_64-OSX.tar.bz2     \
    StereoPipeline-<asp version>-<date>-arm64-OSX.tar.bz2; do

    gh release upload <asp version> $file \
      -R NeoGeographyToolkit/StereoPipeline
  done

Alternatively, these can be uploaded from a web browser.

.. _zenodo:

Zenodo link for the release
~~~~~~~~~~~~~~~~~~~~~~~~~~~

Creating a release will trigger producing the Zenodo permanent link (after a few
minutes). That link cannot be changed, and the text it copies from the release
notes cannot be changed either.

It is very important to *create the release just once for the given tag*.
Otherwise, the Zenodo permanent link will always point to the earliest attempt
at making the release. It is fine to later overwrite the binaries for this
release, or even to upload them later. Just do not delete and recreate the
release page itself.

Do not just rename the latest automatically uploaded daily build, as that will
create an incorrect Zenodo link.

Wait for Zenodo to mint the link for this release, then visit the Zenodo page at
https://doi.org/10.5281/zenodo.598174 (which always points to the latest
version, and lists all versions) and find there this release's URL. The daily
builds get their own DOI too, so pick the one whose version is the release tag.
Put it at the top of
`README.rst
<https://github.com/NeoGeographyToolkit/StereoPipeline/blob/master/README.rst>`_,
in the appropriate ``target`` field.

*Increment the version in the image field right above that.*

Add this link also to ``docs/news.rst``, as a ``DOI:`` line under the section
name for the current release.

Push this update to GitHub. The new commit will be after the tag for the
release, but that is not an issue. It is best to not change the tag after
the release and Zenodo link got created.

Announce the release
~~~~~~~~~~~~~~~~~~~~

Send an announcement of the new release to the `mailing list
<https://groups.google.com/forum/\#!forum/ames-stereo-pipeline-support>`_ and
to ``stereo-pipeline@lists.nasa.gov``, with a link to the GitHub release page.

Post-release work
~~~~~~~~~~~~~~~~~

In anticipation of the next feature release, increment the version number in
``src/CMakeLists.txt`` in *both* the VisionWorkbench and ASP repositories, and
append ``-alpha`` to it. See https://semver.org for guidance on versions.

Add a new ``Changes since last release`` section at the top of
``docs/news.rst``.
