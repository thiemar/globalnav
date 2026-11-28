#!/bin/sh
# Regenerate src/dronecan/dronecan.[ch], the application's DroneCAN types, transport and node
# services, with sfwa-dronecan (https://github.com/sfwa/dronecan).
#
#   tools/gen_dronecan.sh [SFWA_DRONECAN_DIR] [UPSTREAM_DSDL_DIR]
#
# Defaults: ../dronecan next to this repository, and the standard DSDL its conformance run
# fetched (python3 conformance/run.py there).
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
dc=${1:-$here/../dronecan}
dsdl=${2:-$dc/conformance/build/upstream/DSDL}
[ -d "$dsdl/uavcan" ] || { echo "no DSDL at $dsdl (run python3 conformance/run.py in sfwa-dronecan)" >&2; exit 1; }

# Both directions of every type: the firmware links only the functions it calls (via
# -ffunction-sections / --gc-sections), and the host tests use the other direction to act as
# peer nodes on the bus.
PYTHONPATH="$dc/python" python3 -m sfwa_dronecan generate -o "$here/src/dronecan" \
    --frame classic --no-reflective --services node,allocation \
    -t uavcan.equipment.gnss.Fix2=both \
    -t uavcan.equipment.gnss.Fix=both \
    -t uavcan.equipment.gnss.Auxiliary=both \
    -t uavcan.equipment.gnss.RTCMStream=both \
    -t uavcan.protocol.GlobalTimeSync=both \
    -t uavcan.protocol.param.GetSet=both \
    -t uavcan.protocol.param.ExecuteOpcode=both \
    -t uavcan.protocol.file.BeginFirmwareUpdate=both \
    -t uavcan.protocol.RestartNode=both \
    -t uavcan.protocol.GetNodeInfo=both \
    -t uavcan.protocol.NodeStatus=both \
    "$dsdl/uavcan"
