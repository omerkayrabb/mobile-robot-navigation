#!/usr/bin/env bash
# Run from a terminal already configured for the assigned school simulator.
set -euo pipefail
run_id="${1:-test1}"
robot_name="${ROBOT_NAME:-omer_bekar_tb3}"
if [[ ! "$run_id" =~ ^[A-Za-z0-9_-]+$ ]]; then
  echo 'Use a run ID such as test1, test2, 1, 2, 3, or 4.' >&2
  exit 1
fi
if [[ "$robot_name" != 'omer_bekar_tb3' ]]; then
  echo 'This runner is configured for omer_bekar_tb3. Check ROBOT_NAME.' >&2
  exit 1
fi
bag_file="$HOME/hw3_${USER}_${run_id}.bag"
if [[ -e "$bag_file" || -e "$bag_file.active" ]]; then
  echo "Recording already exists: $bag_file. Choose a NEW run ID; no file was changed." >&2
  exit 1
fi
ros_nodes="$(rosnode list)"
if printf '%s\n' "$ros_nodes" | grep -Eq "^/${robot_name}/(hw3_navigator|hw3_recorder|amcl|move_base|map_server)$"; then
  echo 'An earlier HW3 launch is still present. Stop it before starting another run.' >&2
  exit 1
fi
python3 - "$robot_name" <<'PY'
import json
import sys
import rospy
from std_srvs.srv import Trigger
rospy.init_node('hw3_preflight', anonymous=True)
name = '/' + sys.argv[1] + '/hw3/status'
rospy.wait_for_service(name, timeout=15.0)
result = rospy.ServiceProxy(name, Trigger)()
if not result.success or json.loads(result.message).get('active') is not False:
    sys.exit('Robot active or status invalid. Stop old launch and use your hw3/despawn service first.')
if not rospy.get_param('/use_sim_time', False):
    sys.exit('Expected /use_sim_time=true. Check the assigned simulator environment.')
print('Preflight OK. Starting a new independent run.')
PY
exec roslaunch hw3_omer_bekar hw3.launch "robot_name:=$robot_name" "run_id:=$run_id" "bag_file:=$bag_file"
