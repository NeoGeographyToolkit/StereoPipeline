#!/bin/bash

# Save the macOS ASP dependencies as a BinaryBuilder release, for the Mac cloud
# builds (build_test.sh) and for building ASP on a Mac. Run on a Mac that has
# the asp_deps and python_isis10 conda envs for the target platform (osx-arm64,
# or osx-64, which can be built on an ARM Mac under Rosetta). The Mac analog of
# save_linux_deps.sh. Uses conda-pack, as a conda env is not relocatable by a
# plain tar (conda-pack records the baked prefix, the consumer runs the bundled
# conda-unpack).
#
# The env must be solved with CONDA_OVERRIDE_OSX=11.0, so it runs on older
# macOS versions. The deps tarball excludes VW and ASP, which the cloud build
# makes from source, and the elas plugin, which build_test.sh builds.
#
# Usage:
#   save_mac_deps.sh <tag> [--asp-deps <env>] [--python <env>] [--no-upload]
#                          [--test]
# The env names default to asp_deps and python_isis10. --no-upload only packs.
# --test unpacks the result in a temporary dir, runs conda-unpack and re-signs,
# and checks that a few tools run. The tag must match build_test.sh.

set -euo pipefail
# The upload helper sits next to this script
upload_asset=$(cd "$(dirname "$0")" && pwd)/upload_release_asset.sh

if [ "$#" -lt 1 ]; then
  echo "Usage: $0 <tag> [--asp-deps <env>] [--python <env>] [--no-upload] [--test]"
  exit 1
fi
tag=$1; shift
aspDepsEnv=asp_deps
pythonEnv=python_isis10
upload=1
runTest=0
while [ "$#" -gt 0 ]; do
  case "$1" in
    --asp-deps)  aspDepsEnv=$2; shift 2 ;;
    --python)    pythonEnv=$2;  shift 2 ;;
    --no-upload) upload=0;      shift ;;
    --test)      runTest=1;     shift ;;
    *) echo "Unknown option: $1"; exit 1 ;;
  esac
done

here=$(cd "$(dirname "$0")" && pwd)
conda=$(ls -d $HOME/*conda3/bin/conda | head -1)
aspDepsPrefix=$($conda env list | awk -v e=$aspDepsEnv '$1==e{print $NF}')
pythonPrefix=$($conda env list | awk -v e=$pythonEnv '$1==e{print $NF}')
if [ -z "$aspDepsPrefix" ] || [ -z "$pythonPrefix" ]; then
  echo "Error: could not find the envs $aspDepsEnv and $pythonEnv"
  exit 1
fi

# Refuse to pack an env that diverges from conda-meta. conda-pack ships the
# conda-meta recorded files, not ones installed over the prefix.
echo "Auditing $aspDepsPrefix for files changed after install..."
python3 "$here/audit_env_overlays.py" "$aspDepsPrefix"

# A package missing from the conda package cache is packed without relocation
# info, and the tarball then works only at the pack prefix. That is fatal.
pack_env() {
  local prefix=$1 out=$2; shift 2
  $conda pack -p "$prefix" -o "$out" --n-threads 4 --force \
    --ignore-missing-files "$@" 2>&1 | tee "$out.log"
  if grep -q -i "uncached" "$out.log"; then
    echo "Error: packages without a package cache entry in $prefix"
    exit 1
  fi
}

echo "Packing $aspDepsEnv (excluding VW, ASP, and elas)..."
pack_env "$aspDepsPrefix" asp_deps.tar.gz            \
  --exclude "lib/libVw*" --exclude "lib/libAsp*"     \
  --exclude "include/vw/*" --exclude "include/asp/*" \
  --exclude "plugins/stereo/elas/*"

echo "Packing $pythonEnv..."
pack_env "$pythonPrefix" python_isis10.tar.gz

# GitHub release assets must be under 2 GB. Split asp_deps if needed into
# asp_deps_p1.tar.gz and asp_deps_p2.tar.gz (build_test.sh does
# cat asp_deps_p*.tar.gz | tar xzf -). The split size is in bytes.
rm -f asp_deps_p1.tar.gz asp_deps_p2.tar.gz
sz=$(stat -f %z asp_deps.tar.gz)
if [ "$sz" -gt 1900000000 ]; then
  echo "asp_deps.tar.gz is $sz bytes, splitting it in two parts"
  split -b 1900000000 asp_deps.tar.gz asp_deps_part_
  mv asp_deps_part_aa asp_deps_p1.tar.gz
  mv asp_deps_part_ab asp_deps_p2.tar.gz
  rm -f asp_deps.tar.gz
else
  mv asp_deps.tar.gz asp_deps_p1.tar.gz
fi
ls -l asp_deps_p*.tar.gz python_isis10.tar.gz

if [ "$runTest" = 1 ]; then
  # A shorter prefix than the pack one, as conda-unpack needs that.
  t=$(mktemp -d /tmp/adt.XXXX)
  echo "Testing the tarballs in $t..."
  mkdir -p $t/asp_deps $t/python_isis10
  cat asp_deps_p*.tar.gz | tar xzf - -C $t/asp_deps
  tar xzf python_isis10.tar.gz -C $t/python_isis10
  # The osx-64 envs run under Rosetta on an ARM Mac.
  archCmd=""
  if file -L $t/asp_deps/bin/python | grep -q x86_64; then archCmd="arch -x86_64"; fi
  for e in asp_deps python_isis10; do
    $archCmd $t/$e/bin/python $t/$e/bin/conda-unpack
    find $t/$e -type f \( -name "*.dylib" -o -name "*.so" -o -perm -u+x \) \
      -print0 | xargs -0 -P8 codesign --force -s - 2>/dev/null || true
  done
  (
    export PATH=$t/asp_deps/bin:/usr/bin:/bin
    unset DYLD_LIBRARY_PATH PROJ_DATA GDAL_DATA CONDA_PREFIX
    $archCmd gdalinfo --version
    $archCmd python -c "import ale, cv2, numpy, osgeo; print('asp_deps imports ok')"
    $archCmd $t/python_isis10/bin/python -c \
      "import numpy, scipy, osgeo; print('python_isis10 imports ok')"
  )
  echo "Test passed. The test dir $t can be removed."
fi

if [ "$upload" = 0 ]; then
  echo "Packed, not uploaded."
  exit 0
fi

# Replace each asset of the existing release with upload_release_asset.sh, which
# keeps the old asset until the new one is in, or create the release if the tag
# is absent.
gh=$(ls -d $HOME/*conda3/envs/gh/bin/gh 2>/dev/null | head -1)
repo=NeoGeographyToolkit/BinaryBuilder
if $gh api "repos/$repo/releases/tags/$tag" >/dev/null 2>&1; then
  for f in asp_deps_p1.tar.gz asp_deps_p2.tar.gz python_isis10.tar.gz; do
    if [ -f $f ]; then
      $upload_asset "$tag" "$repo" $f
    fi
  done
  if [ ! -f asp_deps_p2.tar.gz ]; then
    # Drop a stale p2 from a prior 2-part split, else the consumer's
    # cat asp_deps_p*.tar.gz appends garbage.
    $gh release delete-asset "$tag" -R "$repo" asp_deps_p2.tar.gz -y 2>/dev/null || true
  fi
else
  $gh release create "$tag" -R "$repo" -t "$tag" \
    -n "macOS ASP deps (conda-pack, VW and ASP excluded)" \
    asp_deps_p1.tar.gz python_isis10.tar.gz
  if [ -f asp_deps_p2.tar.gz ]; then
    $gh release upload "$tag" -R "$repo" asp_deps_p2.tar.gz
  fi
fi
echo "Uploaded $tag to $repo"
