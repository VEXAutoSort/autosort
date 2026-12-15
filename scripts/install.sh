#!/usr/bin/env bash
# One-shot setup: a Python 3.12 venv + every dependency.
# Run once:  ./scripts/install.sh            (laptop: sim and tests)
#            ./scripts/install.sh --hardware (the machine)
set -e
cd "$(dirname "$0")/.."

command -v python3.12 >/dev/null || { echo "Install Python 3.12 first (brew install python@3.12)"; exit 1; }

python3.12 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
# On the machine itself:  ./scripts/install.sh --hardware   (lerobot, servo SDK, Kasa)
if [ "$1" = "--hardware" ]; then
  pip install -e ".[hardware,dev]"
else
  pip install -e ".[dev]"
fi

echo
echo "Done. Next:"
echo "  source .venv/bin/activate"
echo "  ./scripts/find_ports.sh      # get your USB ports, put them in config.yaml"
echo "  python run.py --sim          # test the whole loop with no hardware"
