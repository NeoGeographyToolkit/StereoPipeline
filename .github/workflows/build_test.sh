#!/bin/bash

# This is run by GitHub Actions to build and test ASP on macOS ARM64, macOS
# x86_64, and Linux aarch64. What differs between these is set in the platform
# section below. See docs/building_asp.rst for detailed build commands for ASP
# and its dependencies.

# Track infrastructure failures separately from test failures.
# Infrastructure failures (build, packaging) are fatal.
# Test validation failures are reported but not fatal.
build_failed=0
unit_test_failed=0

# Record the location where the script is running, which should
# be the base of the StereoPipeline repo. This must happen first.
aspRepoDir=$(pwd) # same as $HOME/work/StereoPipeline/StereoPipeline
if [ "$(basename $aspRepoDir)" != "StereoPipeline" ]; then
    # Check that base dir is StereoPipeline
    echo "Error: Directory: $aspRepoDir is not StereoPipeline"
    exit 1
fi
# Other variables
baseDir=$(dirname $aspRepoDir) # one level up
installDir=$baseDir/install

# packageDir will later be uploaded, as set in the yml file
packageDir=$baseDir/packages
testDir=$baseDir/StereoPipelineTest

# Platform. The ASP dependencies are in the BinaryBuilder release with the given
# tag, made with save_mac_deps.sh or save_linux_arm_deps.sh. Sometimes the names
# and versions of these change during development.
# On Linux uname -m is "aarch64", not "arm64" as on Mac.
isMac=""
isMacArm64=""
isLinux=""
case "$(uname -s)-$(uname -m)" in
    Darwin-arm64)
        echo "Platform: Arm64 Mac"
        isMac=1
        isMacArm64=1
        tag=asp_deps_mac_arm64_v4
        ;;
    Darwin-x86_64)
        echo "Platform: Intel Mac"
        isMac=1
        tag=asp_deps_mac_x64_v4
        ;;
    Linux-aarch64)
        echo "Platform: Linux aarch64"
        isLinux=1
        tag=asp_deps_linux_arm_v1
        ;;
    *)
        echo "This script is for macOS ARM64, macOS x86_64, and Linux aarch64 only"
        exit 1
        ;;
esac
envName=asp_deps

# What differs between platforms, other than the steps under isMac and isLinux
# below. cmakeOpts and elasOpts are arrays, so a multi-word value stays one
# argument.
if [ "$isMac" != "" ]; then
    numProc=10
    cc_comp=clang
    cxx_comp=clang++
    libExt=dylib
    # No special linker flags needed. The deps tarball provides x86_64 isis libs
    # and ASP links them with the default toolchain. (The earlier "undefined
    # isis symbol" failures were an ARCH MISMATCH: the deps tarball had arm64
    # isis libs that ld silently ignores on the x86_64 runner, caused by a shared
    # conda pkgs-cache collision at pack time. Fixed by packing the deps with an
    # isolated x86_64 pkgs cache.)
    vwCmakeOpts=(-DCMAKE_OSX_DEPLOYMENT_TARGET=10.10)
    aspCmakeOpts=(-DCMAKE_OSX_DEPLOYMENT_TARGET=10.13)
    elasOpts=()
    # Clone with the system git, as conda's libiconv conflicts with it
    gitCmd=/usr/bin/git
    testWgetOpts=()
else
    numProc=$(nproc)
    cc_comp=aarch64-conda-linux-gnu-gcc
    cxx_comp=aarch64-conda-linux-gnu-g++
    libExt=so
    # The linker options are set once the env is found
    gitCmd=git
    # By the time the test data is fetched the conda env is active, and its wget
    # cannot verify GitHub's certificate. This is a public tarball, so skip that.
    testWgetOpts=(--no-check-certificate)
fi
echo cc_comp=$cc_comp
echo cxx_comp=$cxx_comp

# Robustly fetch a conda-pack tarball to a local file, verifying gzip integrity
# and retrying. A silently partial or failed download otherwise unpacks to an
# EMPTY conda env and fails far downstream in make-dist with a baffling
# "Cannot find python" error (the 2026-08-26 nightly). Fail loudly instead if a
# required asset cannot be obtained.
# A part of a split tarball is not a full gzip stream, so with "part" only the
# size is checked here, and the concatenated parts are checked before unpacking.
# Usage: fetch_tarball <url> <outfile> [required|optional] [part]
fetch_tarball() {
    local url="$1" out="$2" mode="${3:-required}" part="$4" tries i
    if [ "$mode" = "optional" ]; then tries=1; else tries=4; fi
    for (( i=1; i<=tries; i++ )); do
        rm -f "$out"
        if wget --tries=5 --timeout=30 -O "$out" "$url" 2>/dev/null \
             && [ -s "$out" ] && { [ "$part" = "part" ] || gzip -t "$out" 2>/dev/null; }; then
            return 0
        fi
        if [ "$i" -lt "$tries" ]; then
            echo "Retry $i/$tries: $(basename "$url") download failed or corrupt"
            sleep 15
        fi
    done
    rm -f "$out"
    [ "$mode" = "optional" ] && return 1
    echo "Error: could not download a valid $(basename "$url") after $tries attempts"
    exit 1
}

# Unpack a conda-pack tarball, read from stdin, into an env dir, and relocate it
# with conda-unpack. The tarballs are made with macOS tar, which also stores
# AppleDouble sidecar files (._name). These extract as real files on Linux, and
# a stray ._*-DetermineCompiler.cmake aborts every cmake configure, so strip
# them there. GNU tar also warns about the Apple xattr headers, so tar errors
# are silenced.
# Usage: unpack_env <env dir> < tarball
unpack_env() {
    local env="$1"
    mkdir -p "$env"
    tar xzf - -C "$env" 2>/dev/null
    if [ "$isLinux" != "" ]; then
        find "$env" -name '._*' -delete 2>/dev/null
    fi
    "$env/bin/conda-unpack"
}

# Run the unit tests of the current build dir, reported but not fatal. The
# libraries are found through the library path of each platform.
# Usage: run_gtest <name> <output file>
run_gtest() {
    local name="$1" out="$2"
    echo Running $name unit tests
    ( if [ "$isMac" != "" ]; then
          export DYLD_FALLBACK_LIBRARY_PATH=$envPath/lib
      else
          export LD_LIBRARY_PATH=$installDir/lib:$envPath/lib:$LD_LIBRARY_PATH
      fi
      export ISISROOT=$envPath
      export ISISDATA=$HOME/isisdata
      export PROJ_DATA=$envPath/share/proj
      export GDAL_DATA=$envPath/share/gdal
      export PROJ_LIB=$envPath/share/proj
      make gtest_all ) > $out 2>&1
    if [ $? -ne 0 ]; then echo "$name unit tests failed"; unit_test_failed=1; fi
    tail -n 200 $out
}

# Fetch and unpack the ASP dependencies. These are conda-pack tarballs,
# relocatable, as the bundled conda-unpack rewrites the baked prefix on this
# runner. asp_deps may be split into parts under the GitHub 2 GB asset limit,
# and the cat-glob handles 1 or more parts. The python env is a separate
# tarball. conda is not on PATH this early, so derive the envs dir from $HOME
# (the env-discovery glob below also expects $HOME/*conda3/envs).
bbUrl=https://github.com/NeoGeographyToolkit/BinaryBuilder/releases/download/${tag}
envParent="$HOME/miniconda3/envs"
fetch_tarball ${bbUrl}/asp_deps_p1.tar.gz   asp_deps_p1.tar.gz   required part
fetch_tarball ${bbUrl}/asp_deps_p2.tar.gz   asp_deps_p2.tar.gz   optional part # may not exist (single part)
fetch_tarball ${bbUrl}/python_isis10.tar.gz python_isis10.tar.gz required
if ! cat asp_deps_p*.tar.gz | gzip -t 2>/dev/null; then
    echo "Error: the asp_deps parts do not form a valid gzip stream"
    exit 1
fi
cat asp_deps_p*.tar.gz | unpack_env "$envParent/asp_deps"
unpack_env "$envParent/python_isis10" < python_isis10.tar.gz

if [ "$isMacArm64" != "" ]; then
    # Re-sign all Mach-O: conda-unpack patches binaries, which invalidates their
    # code signature, and Apple Silicon SIGKILLs binaries with a bad signature
    # (exit 137). An ad-hoc codesign fixes it. x86_64 macOS does not enforce
    # signatures, and Linux has none.
    for e in asp_deps python_isis10; do
        find "$envParent/$e" -type f \( -name '*.dylib' -o -name '*.so' \) -print0 2>/dev/null \
            | xargs -0 -P8 codesign --force -s - 2>/dev/null
        find "$envParent/$e/bin" -type f -perm +111 -print0 2>/dev/null \
            | xargs -0 -P8 codesign --force -s - 2>/dev/null
    done
    # conda-pack drops some unversioned .dylib symlinks that VW/ASP cmake's
    # find_external_library requires (only the versioned lib survives the pack).
    # Recreate them from the first versioned lib found.
    ( cd "$envParent/asp_deps/lib" 2>/dev/null || exit 0
      for stem in libopenblas libnabo libpointmatcher; do
          if [ ! -e "$stem.dylib" ]; then
              v=$(ls "$stem".*.dylib 2>/dev/null | head -1)
              [ -n "$v" ] && ln -sf "$v" "$stem.dylib"
          fi
      done )
fi

# Optional overlay: libraries rebuilt after the tarball was packed, untarred on
# top of the env. It goes away when the tarball is next repacked.
if fetch_tarball ${bbUrl}/asp_deps_overlay.tar.gz asp_deps_overlay.tar.gz optional; then
    echo "Applying asp_deps_overlay.tar.gz"
    tar xzf asp_deps_overlay.tar.gz -C "$envParent/asp_deps" 2>/dev/null
    cat "$envParent/asp_deps/share/asp_deps_overlay/manifest.txt"
    # Re-sign the overlaid libraries, as for the rest of the env on Arm64
    if [ "$isMacArm64" != "" ]; then
        for f in $(tar tzf asp_deps_overlay.tar.gz | grep '\.dylib$'); do
            [ -L "$envParent/asp_deps/$f" ] || codesign --force -s - "$envParent/asp_deps/$f"
        done
    fi
fi

# Sanity-check the python env actually populated. An empty env here is exactly
# what silently broke the 2026-08-26 Linux-arm nightly; fail now with a clear
# message rather than deep inside make-dist.
if [ ! -x "$envParent/python_isis10/bin/python" ]; then
    echo "Error: python_isis10 env is missing bin/python after unpack"
    exit 1
fi
# Free the disk taken by the dependency tarballs, now unpacked
rm -f asp_deps_p*.tar.gz python_isis10.tar.gz asp_deps_overlay.tar.gz

# The env can be in miniconda3 or anaconda3
envPath=$(ls -d $HOME/*conda3/envs/${envName})
if [ ! -d "$envPath" ]; then
    echo "Error: Directory: $envPath does not exist"
    exit 1
fi

if [ "$isLinux" != "" ]; then
    # Linker: conda ISIS leaves some symbols ASP references (e.g.
    # Isis::FileName::expanded()) undefined in libisis (resolved at runtime). On
    # Linux .so undefined symbols are allowed by default, but pass the GNU flag
    # explicitly, plus -lfmt -lm -L for the ASP cmake ABI probe.
    LF="-Wl,--allow-shlib-undefined -lfmt -lm -L$envPath/lib"
    vwCmakeOpts=(-DCMAKE_SHARED_LINKER_FLAGS="$LF" -DCMAKE_EXE_LINKER_FLAGS="$LF")
    aspCmakeOpts=("${vwCmakeOpts[@]}")
fi

# On Mac, check a representative lib from each asp_* dep package is the host
# arch (a wrong-arch dylib is silently ignored by ld and later looks like
# undefined symbols). Check all, not just isis, as they share a build string
# across arches.
if [ "$isMac" != "" ]; then
    wantArch=$(uname -m); [ "$wantArch" = "arm64" ] || wantArch="x86_64"
    archCheckLibs="lib/libcore.dylib lib/libtexture_reconstruction.dylib lib/libmveCore.dylib lib/libtheia.dylib lib/libale.dylib lib/csmplugins/libusgscsm.dylib"
    for rel in $archCheckLibs; do
        [ -e "$envPath/$rel" ] || continue
        gotArch=$(lipo -archs "$envPath/$rel" 2>/dev/null)
        case " $gotArch " in
            *" $wantArch "*) echo "Deps arch OK: $rel=[$gotArch], host=$wantArch" ;;
            *) echo "Error: DEPS TARBALL ARCH MISMATCH - $rel is [$gotArch] but host is $wantArch."
               echo "Re-pack with an isolated CONDA_PKGS_DIRS, force-reinstalling all asp_* packages."
               exit 1 ;;
        esac
    done
fi

export PATH=$envPath/bin:$PATH

# Activate the env. conda may not be on PATH this early (the workflow does not run
# setup-miniconda before this script), and the deps env is conda-pack relocated,
# so use the env's own activate script. This sets CONDA_PREFIX and the compiler
# environment - the conda clang wrapper needs CONDA_PREFIX to find its sysroot and
# headers, otherwise cmake's compiler checks (exp2, log2, ...) fail and the build
# cannot configure.
source "$envPath/bin/activate"

# Build libelas from source. The asp_deps tarball does not ship elas (the old
# code used x86 SSE intrinsics, ported to ARM via sse2neon).
if [ "$isLinux" != "" ]; then
    elasOpts=(-DCMAKE_C_COMPILER=${envPath}/bin/$cc_comp
              -DCMAKE_CXX_COMPILER=${envPath}/bin/$cxx_comp)
fi
mkdir -p $baseDir
cd $baseDir
git clone https://github.com/NeoGeographyToolkit/libelas.git
cd libelas
mkdir -p build
cd build
$envPath/bin/cmake ..                                      \
  -DTIFF_LIBRARY_RELEASE=$envPath/lib/libtiff.$libExt      \
  -DTIFF_INCLUDE_DIR=$envPath/include                      \
  "${elasOpts[@]}"                                         \
  -DCMAKE_CXX_FLAGS=-I$envPath/include
make -j$numProc
ans=$?
if [ "$ans" -ne 0 ]; then
    echo "Error: libelas build failed"
    build_failed=1
fi
mkdir -p $envPath/plugins/stereo/elas/bin
/bin/cp -fv elas $envPath/plugins/stereo/elas/bin/elas

# Build visionworkbench
mkdir -p $baseDir
cd $baseDir
git clone https://github.com/visionworkbench/visionworkbench.git
cd visionworkbench
mkdir -p build
cd build
$envPath/bin/cmake ..                             \
  -DASP_DEPS_DIR=$envPath                         \
  -DCMAKE_INSTALL_PREFIX=$installDir              \
  -DCMAKE_C_COMPILER=${envPath}/bin/$cc_comp      \
  -DCMAKE_CXX_COMPILER=${envPath}/bin/$cxx_comp   \
  "${vwCmakeOpts[@]}"
echo Building VisionWorkbench
make -j$numProc install > /dev/null 2>&1 # this is too verbose

# Log of the build, for inspection, in case it fails.
# This will resume from earlier.
out_build_vw=$(pwd)/output_build_vw.txt
make install > $out_build_vw 2>&1
tail -n 500 $out_build_vw
echo Log of VW build will be saved with the artifacts in $(basename $out_build_vw)

out_gtest_vw=$(pwd)/output_gtest_vw.txt
run_gtest VisionWorkbench $out_gtest_vw

# Build StereoPipeline
cd $aspRepoDir
mkdir -p build
cd build
$envPath/bin/cmake ..                             \
  -DASP_DEPS_DIR=$envPath                         \
  -DCMAKE_INSTALL_PREFIX=$installDir              \
  -DVISIONWORKBENCH_INSTALL_DIR=$installDir       \
  -DCMAKE_C_COMPILER=${envPath}/bin/$cc_comp      \
  -DCMAKE_CXX_COMPILER=${envPath}/bin/$cxx_comp   \
  "${aspCmakeOpts[@]}"
echo Building StereoPipeline
make -j$numProc install > /dev/null 2>&1 # this is too verbose
ans=$?
if [ "$ans" -ne 0 ]; then
    echo "Error: StereoPipeline build failed"
    # Do not exit so we can save the build log
fi

# Log of the build, for inspection in case it fails
out_build_asp=$(pwd)/output_build_asp.txt
make install > $out_build_asp 2>&1
tail -n 500 $out_build_asp
echo Log of ASP build will be saved with the artifacts in $(basename $out_build_asp)

out_gtest_asp=$(pwd)/output_gtest_asp.txt
run_gtest StereoPipeline $out_gtest_asp

if [ "$isMac" != "" ]; then
    # Bugfix for duplicate LC_PATH failure. Wipe all values of LC_PATH.
    for lib in $installDir/lib/*dylib; do
        for f in $(otool -l $lib | grep -A 3 LC_RPATH | grep path | awk '{print $2}'); do
            install_name_tool -delete_rpath  $f $lib
        done
    done
    export DYLD_LIBRARY_PATH=$installDir/lib:$DYLD_LIBRARY_PATH
fi

# Package with BinaryBuilder
echo Packaging the build
cd $baseDir
$gitCmd clone https://github.com/NeoGeographyToolkit/BinaryBuilder
cd BinaryBuilder
num=$(ls -d $HOME/*conda3/envs/python* | wc -l)
# Must have exactly one python env
if [ "$num" -ne 1 ]; then
    echo "Error: Expected exactly one python env, found $num"
    exit 1
fi
export ISISROOT=$envPath
if [ "$isMac" != "" ]; then
    # Do not add $envPath/lib to DYLD_LIBRARY_PATH. Conda's libiconv and ICU libs
    # shadow system frameworks and crash CoreFoundation (Qt6 static init dies with
    # "unrecognized selector" in CFStringGetFileSystemRepresentation on Sequoia).
    # Use DYLD_FALLBACK_LIBRARY_PATH instead - it only kicks in when rpath/install_name
    # lookup fails, so system libs are never shadowed.
    export DYLD_FALLBACK_LIBRARY_PATH=$envPath/lib
    # Qt6 crashes on macOS 15 during os version check in its static initializer.
    # SYSTEM_VERSION_COMPAT=1 tells macOS to report version in a compatible way.
    export SYSTEM_VERSION_COMPAT=1
else
    export LD_LIBRARY_PATH=$installDir/lib:$envPath/lib:$LD_LIBRARY_PATH
fi
./make-dist.py $installDir \
  --asp-deps-dir $envPath  \
  --python-env $(ls -d $HOME/*conda3/envs/python*)
if [ $? -ne 0 ]; then
    echo "Error: make-dist.py failed"
    build_failed=1
fi
# Prepare the package for upload
mkdir -p $packageDir
mv -fv Stereo* $packageDir

# Extract the tarball so we can test it
cd $packageDir
tarBall=$(ls StereoPipeline-*.tar.bz2 | head -n 1)
if [ "$tarBall" == "" ]; then
  echo Cannot find the packaged ASP tarball
  build_failed=1
fi
/usr/bin/time tar xjf $tarBall > /dev/null 2>&1 # this is verbose

# Path to executables
binDir=$packageDir/$tarBall
binDir=${binDir/.tar.bz2/}
binDir=$binDir/bin
export PATH=$binDir:$PATH
echo "Binaries are in $binDir"
if [ ! -d "$binDir" ]; then
    echo "Error: Directory: $binDir does not exist. Build failed."
    build_failed=1
fi

# TODO(oalexan1): Run the tests as a different step in the .yml file.

# Extract the tests. This tarball has both the scripts, test data,
# and the expected results.
# TODO(oalexan1): Must fetch the StereoPipelineTest repo and update
# the scripts extracted from the tarball.
cd $baseDir
echo Testing the build.
# Retry in an outer loop and validate: this ~770 MB asset is served through a
# short-lived signed redirect, so a single slow transfer can expire mid-download
# and leave no file, which then fails the whole suite. gzip -t cannot validate it
# (a plain .tar, not .tar.gz), so check with tar tf.
testUrl=https://github.com/NeoGeographyToolkit/StereoPipelineTest/releases/download/0.0.1/StereoPipelineTest.tar
for i in 1 2 3 4; do
    rm -f StereoPipelineTest.tar
    if wget --tries=5 --timeout=30 "${testWgetOpts[@]}" -O StereoPipelineTest.tar "$testUrl" 2>/dev/null \
         && [ -s StereoPipelineTest.tar ] && tar tf StereoPipelineTest.tar > /dev/null 2>&1; then
        break
    fi
    echo "Retry $i/4: StereoPipelineTest.tar download failed or corrupt"
    sleep 15
done
if [ ! -f "StereoPipelineTest.tar" ] || ! tar tf StereoPipelineTest.tar > /dev/null 2>&1; then
    echo "Error: File: StereoPipelineTest.tar does not exist or is corrupt. Test failed."
    build_failed=1
fi
tar xf StereoPipelineTest.tar > /dev/null 2>&1
# Free the tarball after extraction, to save runner disk
rm -f StereoPipelineTest.tar

# Note: If the test results change, a new tarball with latest scripts and test
# results must be uploaded. That is done by running the script:
# StereoPipeline/.github/workflows/update_mac_tests.sh in the local directory.
# The nightly build script fetches the testa data with the latest and reference
# results in tarball StereoPipelineTest.tar. That artifact will be uploaded
# further down.

# Go to the test dir
if [ ! -d "$testDir" ]; then
    echo "Error: Directory: $testDir does not exist"
    build_failed=1
fi
cd $testDir

# Run the tests. Failed to install pytest, despite trying hard.
# Just run them manually.
reportFile=$(pwd)/output_test.txt
rm -f $reportFile
ans=0
for d in ss*; do
    # Skip unless a directory
    if [ ! -d "$d" ]; then continue; fi

    cd $d
    echo Running test in $(pwd)
    ./run.sh > output.txt 2>&1
    ./validate.sh >> output.txt 2>&1
    ans0=$?
    tail -n 20 output.txt # this can be verbose
    echo "Test $d returned $ans0"
    echo "Test $d returned $ans0" >> $reportFile
    if [ "$ans0" -ne 0 ]; then ans=1; fi # keep record of failures
    cd ..
done
echo ans is $ans

# Set the test status. This is parsed after the build is downloaded.
echo test_status $ans >> $reportFile

if [ "$ans" -eq 0 ]; then
    echo "All tests passed"
else
    # Do not quit, as we want to save the test results
    echo "Some tests failed"
fi

# Create the artifacts dir that will be saved
mkdir -p $packageDir

# Save the resulting test results as part of the artifacts. See above for how
# to use this to update the test results in the cloud.
echo Copying the build
(cd $testDir/..; tar cf $packageDir/$(basename $testDir).tar $(basename $testDir))

# Save these logs as part of the artifacts
echo Copying the logs
cp -rfv $out_build_vw $out_build_asp $out_gtest_vw $out_gtest_asp $reportFile $packageDir

# Wipe the extracted tarball so we do not upload it
# TODO(oalexan1): Consider extracting it to a different location to start with
rm -rfv $(dirname $binDir) > /dev/null 2>&1

# Exit with failure if build/packaging broke (infrastructure failure)
if [ "$build_failed" -ne 0 ]; then
    echo "Build or packaging failed (see errors above)"
    exit 1
fi

# Fold unit-test failures into the test status
if [ "$unit_test_failed" -ne 0 ]; then ans=1; fi

# Exit with test status so CI reports failure when tests fail
exit $ans
