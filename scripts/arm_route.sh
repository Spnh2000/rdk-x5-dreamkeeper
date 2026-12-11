#!/bin/bash
# Give the RDK X5 a route to the FR5 controller over eth0.
#
# The route is temporary: it is lost when the board restarts or the Ethernet
# link drops (NetworkManager re-applies the eth0 profile). Run it again then;
# fr5_state_node logs "cannot reach the controller" when it is missing.
# The addresses are passed in and never stored in the repository:
#
#   FR5_IP=<controller ip> LOCAL_IP=<free address in the controller's subnet> scripts/arm_route.sh
set -e
: "${FR5_IP:?set FR5_IP to the controller address}"
: "${LOCAL_IP:?set LOCAL_IP to a free address in the controller subnet}"
DEV=${DEV:-eth0}

ip -4 addr show dev "$DEV" | grep -q " $LOCAL_IP/" || sudo ip addr add "$LOCAL_IP/32" dev "$DEV"
ip route show "$FR5_IP" | grep -q . || sudo ip route add "$FR5_IP/32" dev "$DEV" src "$LOCAL_IP"
if ping -c 1 -W 1 "$FR5_IP" >/dev/null; then
    echo "controller reachable over $DEV"
else
    echo "controller NOT reachable over $DEV" >&2
    exit 1
fi
