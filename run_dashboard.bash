#!/usr/bin/env bash
# Run both workflows under one ROS launch supervisor.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
fail() { echo "Dashboard: $*" >&2; exit 1; }

source /opt/ros/humble/setup.bash
if [[ -f .amr_install/setup.bash ]]; then source .amr_install/setup.bash; fi
[[ -f install/setup.bash ]] || fail "Build the workspace first (see RUN_DASHBOARD_COMMANDS.txt)."
source install/setup.bash
share=$(ros2 pkg prefix --share datacenter_task_manager)
[[ -f "$share/launch/dashboard.launch.py" ]] || fail "Rebuild datacenter_server_control and datacenter_task_manager."
ros2 pkg prefix rosbridge_server >/dev/null || fail "Install ros-humble-rosbridge-server."
ros2 interface show datacenter_server_control/srv/HddDashboardCommand >/dev/null || fail "Rebuild datacenter_server_control."
[[ -f src/dashboard/frontend/node_modules/vite/package.json ]] || fail "Run npm ci in src/dashboard/frontend."
node -e 'const [major,minor]=process.versions.node.split(".").map(Number);process.exit(major>22 || major===22 && minor>=12 ? 0 : 1)' || fail "Use Node.js 22.12 or newer."
source "$HOME/.venv-bay-rfdetr/bin/activate"
models="$PWD/src/datacenter_vision_control/datacenter_vision_control/models"
export RFDETR_WEIGHTS="$models/weights.pt"
[[ -r "$RFDETR_WEIGHTS" && -r "$models/weights_status_lights.pt" ]] || fail "Missing detector weights in $models."
/usr/bin/python3 - <<'PY'
import os
import socket
from urllib.parse import urlparse

master = urlparse(os.environ.get('GAZEBO_MASTER_URI', 'http://localhost:11345'))
for port, service in [(master.port, 'Gazebo'), (8765, 'monitor'), (9090, 'rosbridge'), (5173, 'dashboard')]:
    with socket.socket() as sock:
        if sock.connect_ex(('127.0.0.1', port)) == 0:
            raise SystemExit(f'{service} port {port} is in use. Stop the existing launch before starting the dashboard.')
PY
echo "Live dashboard: http://127.0.0.1:5173/live · ROS logs: ${ROS_LOG_DIR:-$HOME/.ros/log} · Ctrl+C stops this launch."
exec ros2 launch datacenter_task_manager dashboard.launch.py dashboard_dir:="$PWD/src/dashboard"
