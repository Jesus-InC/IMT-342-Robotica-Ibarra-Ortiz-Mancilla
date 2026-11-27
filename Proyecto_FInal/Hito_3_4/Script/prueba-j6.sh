#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p salidas
export PYTHONUNBUFFERED=1
./ensayo.sh --real --arrancar --ejes 6 --amplitud 1 2>&1 | tee "salidas/terminal_j6_$(date +%Y%m%d_%H%M%S).log"
