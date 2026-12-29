#!/usr/bin/env python3

# Check that a Linux conda env runs on glibc no newer than a given version (default
# 2.17, the floor the ASP tarballs promise). Two checks: no package in conda-meta
# depends on a newer __glibc, and no ELF file references a newer GLIBC_ symbol
# version (objdump -T). Prints the offenders and exits 1 if any are found.
#
# Usage: check_env_glibc.py <env-prefix> [--max-glibc 2.17]
#
# An env solved on a newer system picks packages built for that glibc. Solve it with
# CONDA_OVERRIDE_GLIBC=2.17 to get packages that run on older systems.

import argparse, glob, json, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

def to_tuple(v):
  return tuple(int(x) for x in v.split('.') if x.isdigit())

def check_conda_meta(prefix, max_v):
  bad = []
  for f in sorted(glob.glob(os.path.join(prefix, 'conda-meta', '*.json'))):
    with open(f) as fh:
      meta = json.load(fh)
    for dep in meta.get('depends', []):
      if not dep.startswith('__glibc'):
        continue
      m = re.search(r'>=\s*([0-9.]+)', dep)
      if m and to_tuple(m.group(1)) > max_v:
        bad.append('%s: %s' % (os.path.basename(f)[:-5], dep))
  return bad

def is_elf(path):
  try:
    with open(path, 'rb') as fh:
      return fh.read(4) == b'\x7fELF'
  except OSError:
    return False

def max_glibc(objdump, path):
  out = subprocess.run([objdump, '-T', path], capture_output=True,
                       text=True).stdout
  vers = [to_tuple(v) for v in re.findall(r'GLIBC_([0-9.]+)', out)]
  return max(vers) if vers else None

def check_elf(prefix, max_v, objdump):
  files = []
  for root, dirs, names in os.walk(prefix):
    if os.path.basename(root) == 'conda-meta':
      continue
    for n in names:
      p = os.path.join(root, n)
      if not os.path.islink(p) and is_elf(p):
        files.append(p)
  with ThreadPoolExecutor(max_workers=8) as ex:
    vers = list(ex.map(lambda p: max_glibc(objdump, p), files))
  bad = ['%s: GLIBC_%s' % (os.path.relpath(p, prefix), '.'.join(map(str, v)))
         for p, v in zip(files, vers) if v is not None and v > max_v]
  return bad, len(files)

def main():
  parser = argparse.ArgumentParser(description='Check the glibc floor of a conda env.')
  parser.add_argument('prefix', help='The conda env prefix.')
  parser.add_argument('--max-glibc', default='2.17',
                      help='The newest glibc the env may need (default 2.17).')
  args = parser.parse_args()
  max_v = to_tuple(args.max_glibc)

  objdump = shutil.which('objdump')
  if objdump is None:
    print('Error: objdump not found. Install binutils.')
    return 1

  bad_meta = check_conda_meta(args.prefix, max_v)
  bad_elf, num_elf = check_elf(args.prefix, max_v, objdump)
  print('Checked %s: %d ELF files, max allowed glibc %s.' %
        (args.prefix, num_elf, args.max_glibc))
  for b in bad_meta:
    print('Package needs newer glibc: ' + b)
  for b in bad_elf:
    print('File needs newer glibc: ' + b)
  if bad_meta or bad_elf:
    print('Error: the env needs glibc newer than %s. Recreate it with '
          'CONDA_OVERRIDE_GLIBC=%s.' % (args.max_glibc, args.max_glibc))
    return 1
  print('glibc check passed.')
  return 0

if __name__ == '__main__':
  sys.exit(main())
