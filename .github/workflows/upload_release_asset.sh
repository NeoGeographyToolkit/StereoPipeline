#!/bin/bash
# Upload a file to an existing GitHub release, replacing the asset of the same name
# without a window where the release lacks it. The old asset is renamed to
# backup_<name> first, the new one is uploaded, and only then is the backup deleted.
# If the upload fails, any partial asset is removed and the backup gets its name back.
# Usage: upload_release_asset.sh <tag> <owner/repo> <file>
set -euo pipefail
if [ $# -ne 3 ]; then
  echo "Usage: $0 <tag> <owner/repo> <file>" >&2
  exit 1
fi
tag=$1
repo=$2
file=$3
name=$(basename "$file")
gh=$(ls -d $HOME/*conda3/envs/gh/bin/gh 2>/dev/null | head -1)

# The id of the release asset with the given name, or empty
asset_id() {
  $gh api "repos/$repo/releases/tags/$tag" \
    --jq ".assets[] | select(.name == \"$1\") | .id"
}

old_id=$(asset_id "$name")
bak_id=$(asset_id "backup_$name")
if [ -n "$old_id" ]; then
  # The current asset is the good copy, so a backup from an earlier run is stale
  if [ -n "$bak_id" ]; then
    $gh api -X DELETE "repos/$repo/releases/assets/$bak_id"
  fi
  $gh api -X PATCH "repos/$repo/releases/assets/$old_id" \
    -f name="backup_$name" > /dev/null
else
  # An earlier run failed after the rename. Its backup is the good copy.
  old_id=$bak_id
fi

echo "$(date) upload $name to $repo $tag"
if ! $gh release upload "$tag" -R "$repo" "$file"; then
  echo "Upload of $name failed, restoring the previous asset" >&2
  part_id=$(asset_id "$name")
  if [ -n "$part_id" ]; then
    $gh api -X DELETE "repos/$repo/releases/assets/$part_id"
  fi
  if [ -n "$old_id" ]; then
    $gh api -X PATCH "repos/$repo/releases/assets/$old_id" \
      -f name="$name" > /dev/null
  fi
  exit 1
fi

if [ -n "$old_id" ]; then
  $gh api -X DELETE "repos/$repo/releases/assets/$old_id"
fi
echo "$(date) uploaded $name"
