#!/usr/bin/env bash
# Installs dependencies only; does not change boot settings, enable services or run motor.
set -euo pipefail
case "${1:-}" in
  node1) packages=(python3 python3-numpy python3-tk python3-pil fonts-dejavu-core iproute2 can-utils);;
  node2) packages=(python3 python3-lgpio python3-gpiozero python3-smbus i2c-tools iproute2 can-utils);;
  *) echo "Usage: bash scripts/install.sh node1|node2" >&2; exit 2;;
esac
sudo apt-get update
sudo apt-get install -y "${packages[@]}"
printf '%s\n' 'Dependencies installed. No motor process started. Verify OS/driver compatibility and existing wiring before operation.'
