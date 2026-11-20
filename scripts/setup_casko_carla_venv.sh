#!/usr/bin/env bash
# Clone the existing Python 3.8 environment and select the local CARLA build.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_venv="${B2D_SOURCE_VENV:-${root}/b2d_zoo.venv}"
target="${B2D_CASKO_VENV:-${root}/b2d_zoo-casko-carla.venv}"
carla="${CASKO_CARLA_ROOT:-${root}/../carla-casko}"
engine="${CASKO_UE4_ROOT:-${root}/../carla-casko-engine}"
carla="$(cd "${carla}" && pwd)"
engine="$(cd "${engine}" && pwd)"
source_venv="$(cd "${source_venv}" && pwd)"
wheel="${carla}/PythonAPI/carla/dist/carla-0.9.15-cp38-cp38-linux_x86_64.whl"
[[ ! -e "${target}" ]] || { echo "Target already exists: ${target}" >&2; exit 1; }
[[ -f "${wheel}" && -x "${carla}/CarlaUE4.sh" && -x "${engine}/Engine/Binaries/Linux/UE4Editor" ]] || { echo 'Missing CARLA wheel, server wrapper, or UE4Editor' >&2; exit 1; }
command -v uv >/dev/null || { echo 'uv is required to install the local wheel' >&2; exit 1; }
cp -a --reflink=auto "${source_venv}" "${target}"
target="$(cd "${target}" && pwd)"
# Relocate text entry points and activation scripts; do not touch binaries or symlinks.
"${target}/bin/python" - "${source_venv}" "${target}" "${carla}" "${engine}" <<'PY'
import os, pathlib, shlex, sys
old, new, carla, engine = sys.argv[1:]
bin_dir = pathlib.Path(new) / 'bin'
for path in bin_dir.iterdir():
    if path.is_symlink() or not path.is_file():
        continue
    data = path.read_bytes()
    if b'\0' not in data and old.encode() in data:
        path.write_bytes(data.replace(old.encode(), new.encode()))
activate = bin_dir / 'activate'
text = activate.read_text()
marker = '    unset VIRTUAL_ENV\n'
restore = '''    if [ "${_B2D_CASKO_ACTIVE-}" = 1 ]; then
        for _b2d_var in CARLA_ROOT UE4_ROOT B2D_ZOO_VENV; do
            _b2d_saved="_B2D_SAVED_${_b2d_var}"
            _b2d_saved_set="${_b2d_saved}_SET"
            if [ "${!_b2d_saved_set-}" = 1 ]; then
                printf -v "$_b2d_var" '%s' "${!_b2d_saved}"
                export "$_b2d_var"
            else
                unset "$_b2d_var"
            fi
            unset "_B2D_SAVED_${_b2d_var}" "_B2D_SAVED_${_b2d_var}_SET"
        done
        unset _B2D_CASKO_ACTIVE _b2d_var _b2d_saved _b2d_saved_set
    fi
'''
assert text.count(marker) == 1
text = text.replace(marker, restore + marker)
text += '''\n# Local CARLA selection; restored by deactivate.\nfor _b2d_var in CARLA_ROOT UE4_ROOT B2D_ZOO_VENV; do
    if [ "${!_b2d_var+x}" ]; then
        printf -v "_B2D_SAVED_${_b2d_var}" '%s' "${!_b2d_var}"
        printf -v "_B2D_SAVED_${_b2d_var}_SET" '%s' 1
    fi
done
_B2D_CASKO_ACTIVE=1\n'''
for name, value in [('CARLA_ROOT', carla), ('UE4_ROOT', engine), ('B2D_ZOO_VENV', new)]:
    text += 'export {}={}\n'.format(name, shlex.quote(value))
text += 'unset _b2d_var\n'
activate.write_text(text)
pth = pathlib.Path(new) / 'lib/python3.8/site-packages/carla.pth'
if pth.exists():
    pth.unlink()
PY
uv pip install --python "${target}/bin/python" --no-deps "${wheel}"
printf 'Created %s\nActivate with: source %s/bin/activate\n' "${target}" "${target}"
