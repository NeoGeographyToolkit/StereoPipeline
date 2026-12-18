#!/bin/bash

# Save the linux-aarch64 ASP dependencies as a BinaryBuilder release, for the
# build_test_linux_arm.yml cloud nightly. Run on a linux-aarch64 machine (or in
# the linux-arm Docker container) that has the asp_deps + python_isis10 conda
# envs built from the nasa-ames channel (our =asp* stack: isis asp_2, ale asp_6,
# usgscsm asp_5, VW asp_7, breakup asp_1, stereo-pipeline asp_7). Analogous to
# save_mac_deps.sh, but uses conda-pack (envs are NOT relocatable by plain tar).
#
# Usage: ./save_linux_arm_deps.sh [tag]   (default tag: asp_deps_linux_arm_v1)
#
# The deps tarball EXCLUDES VW + ASP (lib/libVw*, lib/libAsp*, include/vw,
# include/asp) - the nightly rebuilds those from source into a separate
# installDir. It KEEPS the inline deps (libnabo, libpointmatcher, fgr/FGR, geoid/
# libegm2008) + theia/voxblox/texrecon/cgal headers - the ASP source build needs
# them (build_test_linux_arm.sh only builds libelas inline). BLAS is openblas
# (aarch64 blis 2.0 aborts at runtime in a VM).

set -e
tag=${1:-asp_deps_linux_arm_v1}

here=$(cd "$(dirname "$0")" && pwd)

# The tarballs promise glibc 2.17. Refuse to pack an env that needs newer (an env
# solved without CONDA_OVERRIDE_GLIBC=2.17 picks packages built for the host glibc).
for e in asp_deps python_isis10; do
  python3 "$here/check_env_glibc.py" "$(conda env list | awk -v e=$e '$1==e{print $NF}')"
done

# conda-pack must be installed (conda install -n base conda-pack)
echo "Packing asp_deps (excluding VW/ASP)..."
conda pack -n asp_deps -o asp_deps.tar.gz --n-threads 4 --force \
  --exclude "lib/libVw*" --exclude "lib/libAsp*" \
  --exclude "include/vw/*" --exclude "include/asp/*"

echo "Packing python_isis10..."
conda pack -n python_isis10 -o python_isis10.tar.gz --n-threads 4 --force

# GitHub release assets cap at 2 GB. Split asp_deps if needed into 2 GB parts
# named asp_deps_p1.tar.gz, asp_deps_p2.tar.gz (build_test_linux_arm.sh does
# `cat asp_deps_p*.tar.gz | tar xzf -`). If it fits, just rename to _p1.
sz=$(stat -c %s asp_deps.tar.gz 2>/dev/null || stat -f %z asp_deps.tar.gz)
if [ "$sz" -gt 1900000000 ]; then
    echo "asp_deps.tar.gz is $sz bytes (> ~1.9 GB) - splitting into 2 GB parts"
    split -b 1900M -d -a 1 asp_deps.tar.gz asp_deps_p
    mv asp_deps_p0 asp_deps_p1.tar.gz
    [ -f asp_deps_p1 ] && mv asp_deps_p1 asp_deps_p2.tar.gz
else
    mv -f asp_deps.tar.gz asp_deps_p1.tar.gz
fi

# Replace each asset of the existing release with upload_release_asset.sh, which
# keeps the old asset until the new one is in, or create the release if the tag
# is absent.
gh=$(ls -d $HOME/*conda3/envs/gh/bin/gh 2>/dev/null | head -1)
repo=NeoGeographyToolkit/BinaryBuilder
if $gh api "repos/$repo/releases/tags/$tag" >/dev/null 2>&1; then
    for f in asp_deps_p1.tar.gz asp_deps_p2.tar.gz python_isis10.tar.gz; do
        if [ -f $f ]; then
            $here/upload_release_asset.sh "$tag" "$repo" $f
        fi
    done
    if [ ! -f asp_deps_p2.tar.gz ]; then
        # Drop a stale p2 from a prior 2-part split, else the consumer's
        # cat asp_deps_p*.tar.gz appends garbage.
        $gh release delete-asset "$tag" -R "$repo" asp_deps_p2.tar.gz -y 2>/dev/null || true
    fi
else
    $gh release create "$tag" -R "$repo" -t "$tag" \
      -n "linux-aarch64 ASP deps (conda-pack, openblas, VW and ASP excluded)" \
      asp_deps_p1.tar.gz python_isis10.tar.gz
    if [ -f asp_deps_p2.tar.gz ]; then
        $gh release upload "$tag" -R "$repo" asp_deps_p2.tar.gz
    fi
fi
echo "Uploaded $tag to $repo"
