#!/usr/bin/env bash
# shellcheck disable=SC1090,SC1091
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo 'Source docker/env.sh instead of executing it' >&2
  exit 2
fi

_edra_source_setups() {
  # Unset the helper immediately, even if a setup script later returns an error.
  unset -f _edra_source_setups
  local -
  set +u
  local meta=/opt/reference/platform-meta.json prefix setup
  local -a overlays=()
  export REFERENCE_PLATFORM_ROOT="${REFERENCE_PLATFORM_ROOT:-/opt/reference}"
  if [[ -z "$EDRA_SERVICE" ]]; then
    if [[ -f "$meta" ]]; then
      EDRA_SERVICE=$(python3 -I -c 'import json,sys; print(json.load(open(sys.argv[1]))["service"])' "$meta") || return 2
    elif [[ -d /opt/px4 ]]; then
      EDRA_SERVICE=sim
    else
      EDRA_SERVICE=core
    fi
  fi
  export EDRA_SERVICE
  if [[ "$EDRA_SERVICE" != core && "$EDRA_SERVICE" != sim ]]; then
    echo "Invalid EDRA_SERVICE: $EDRA_SERVICE" >&2
    return 2
  fi

  if [[ "$EDRA_SKIP_DEV_OVERLAY" != 1 && -n "$REFERENCE_OVERLAYS" ]]; then
    if [[ "$REFERENCE_OVERLAYS" == *$'\n'* || "$REFERENCE_OVERLAYS" == *: ]]; then
      echo 'Invalid REFERENCE_OVERLAYS, run dev-build --clean' >&2
      return 2
    fi
    IFS=: read -ra overlays <<< "$REFERENCE_OVERLAYS"
  fi
  # A separate project needs the platform even while its own overlay is disabled for a build.
  local platform_overlay=''
  if [[ "$REFERENCE_PLATFORM_ROOT" == /workspace && "${REFERENCE_PROJECT_ROOT:-}" == /project ]]; then
    platform_overlay="/workspace/install-$EDRA_SERVICE"
  fi
  # Check overlay path hygiene and baked identity before running any checkout-provided setup code.
  if [[ -n "$EDRA_EXPECT_RELEASE$EDRA_EXPECT_CONTRACT$platform_overlay" || "${#overlays[@]}" -gt 0 ]]; then
    python3 -I - "$REFERENCE_PLATFORM_ROOT/tools" "$meta" "$platform_overlay" "${overlays[@]}" <<'PY' || return 2
import json, os, posixpath, sys
from pathlib import Path
sys.path.insert(0, sys.argv[1])
import platform_meta as pm

meta = Path(sys.argv[2])
expected = (os.getenv(pm.ENV_EXPECT_RELEASE), os.getenv(pm.ENV_EXPECT_CONTRACT))
try:
    image = json.loads(meta.read_text()) if meta.exists() else {}
    if not isinstance(image, dict):
        raise ValueError(f'invalid {meta}')
    actual = (image.get('release_id'), image.get('contract_id'))
    if any(expected) and pm.check_release_pairing(*expected, *actual):
        raise ValueError(f'{meta}: expected release_id/contract_id {expected}, actual {actual}')
    platform, overlays = sys.argv[3], sys.argv[4:]
    # Each stamp describes the overlay order of its own build.
    checks = [(prefix, overlays) for prefix in overlays]
    if platform:
        checks.insert(0, (platform, [platform]))
    for prefix, order in checks:
        if (
            not prefix
            or not prefix.startswith('/')
            or prefix == '/'
            or '//' in prefix
            or posixpath.normpath(prefix) != prefix
        ):
            raise ValueError(f'non-canonical overlay path {prefix!r}')
        prefix_path = Path(prefix)
        if prefix_path.is_symlink():
            raise ValueError(f'symlink overlay path {prefix!r}')
        under_workspace = (
            prefix.startswith('/project/')
            or prefix == '/workspace'
            or prefix.startswith('/workspace/')
            or prefix_path.resolve().is_relative_to(Path('/workspace'))
        )
        if not under_workspace:
            continue
        stamp_path = prefix_path / pm.DEV_STAMP_FILENAME
        if not (meta.exists() or stamp_path.exists()):
            continue
        stamp = pm.validate_dev_stamp(json.loads(stamp_path.read_text()))
        errors = pm.check_release_pairing(*actual, stamp['release_id'], stamp['contract_id'])
        overlay_file = Path('/opt/overlay/overlay-id')
        overlay_id = (overlay_file.read_text().strip() or None) if overlay_file.exists() else None
        if stamp['service'] != os.environ[pm.ENV_SERVICE] or stamp.get('overlay_id') != overlay_id:
            errors.append('service or overlay_id mismatch')
        fingerprint = os.getenv('EDRA_IMAGE_FINGERPRINT')
        if fingerprint and stamp['image_fingerprint'] != fingerprint:
            errors.append('image fingerprint mismatch')
        if stamp['overlays'] != order:
            errors.append('overlay order mismatch')
        if errors:
            raise ValueError(f'{stamp_path}: {", ".join(errors)}')
except (OSError, ValueError) as exc:
    print(f'{exc}. Check the platform images or run dev-build --clean.', file=sys.stderr)
    sys.exit(2)
PY
  fi

  # Default Linux UDP receive buffers (208 KiB) drop fragments of multi-MiB BEST_EFFORT Image samples and
  # tiny CameraInfo packets alike. Request 4 MB sockets for the bare compose default; custom values stay untouched.
  if [[ "${FASTDDS_BUILTIN_TRANSPORTS:-}" == UDPv4 ]]; then
    export FASTDDS_BUILTIN_TRANSPORTS='UDPv4?sockets_size=4MB'
  fi

  source /opt/ros/lyrical/setup.bash || return
  for prefix in /opt/reference/vendor-install /opt/reference/install /opt/overlay/install; do
    if [[ -r "$prefix/local_setup.bash" ]]; then
      source "$prefix/local_setup.bash" || return
    elif [[ -r "$prefix/setup.bash" ]]; then
      source "$prefix/setup.bash" || return
    fi
  done
  if [[ -n "$platform_overlay" ]]; then overlays=("$platform_overlay" "${overlays[@]}"); fi
  for prefix in "${overlays[@]}"; do
    setup="$prefix/local_setup.bash"
    if [[ ! -r "$setup" ]]; then setup="$prefix/setup.bash"; fi
    if [[ -z "$prefix" || ! -r "$setup" ]]; then
      echo "Missing setup for $prefix, run dev-build --clean" >&2
      return 2
    fi
    source "$setup" || return
  done
}
_edra_source_setups
