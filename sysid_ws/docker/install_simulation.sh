#!/usr/bin/env bash
set -euo pipefail

case "${SYSID_SIMULATION:-}" in
    YES|yes|Y|y) ;;
    *)
        echo "Skipping SysId simulation environments."
        exit 0
        ;;
esac

if [[ "$TARGETARCH" != amd64 ]]; then
    echo "The SysId simulation lockfile supports amd64. Set SYSID_SIMULATION= for a collection-only image." >&2
    exit 1
fi

simulation_dir="$HOME/sysid-simulation"
mujoco_dir="$simulation_dir/mujoco"
isaaclab_dir="$simulation_dir/isaaclab"
pace_path=sysid_isaaclab/pace-sim2real/source/pace_sim2real

python3 -m venv "$mujoco_dir"
"$mujoco_dir/bin/python" -m pip install \
    'torch==2.11.0+cpu' --extra-index-url https://download.pytorch.org/whl/cpu
"$mujoco_dir/bin/python" -m pip install 'mujoco[sysid]==3.13.0'

pixi_version=0.87.0
pixi_sha256=8b101f60fcd7a3792e5788f92477f9e5d77ab7aa57f30ab25e244fbf7bac6aa7
pixi_archive=$(mktemp)
trap 'rm -f -- "$pixi_archive"' EXIT
curl --fail --silent --show-error --location --retry 3 \
    "https://github.com/prefix-dev/pixi/releases/download/v$pixi_version/pixi-x86_64-unknown-linux-musl.tar.gz" \
    --output "$pixi_archive"
printf '%s  %s\n' "$pixi_sha256" "$pixi_archive" | sha256sum --check
tar -xzf "$pixi_archive" -C "$HOME/bin" pixi

# Pixi installs PACE from a path relative to the vendored manifest.
mkdir -p "$isaaclab_dir/$pace_path"
cp /tmp/sysid/pixi.toml /tmp/sysid/pixi.lock "$isaaclab_dir/"
cp -R /tmp/sysid/pace_sim2real/. "$isaaclab_dir/$pace_path/"
"$HOME/bin/pixi" install --locked -e isaaclab --manifest-path "$isaaclab_dir/pixi.toml"
