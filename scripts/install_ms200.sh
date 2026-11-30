#!/usr/bin/env bash
set -eo pipefail
command -v g++ >/dev/null && command -v make >/dev/null || { echo "Install build-essential cmake git first (setup_pi.sh does this)."; exit 1; }
source /opt/ros/jazzy/setup.bash
driver_ws=${1:-"$HOME/jar_drivers_ws"}
driver_ref=4d1751375857857ae674f3826518b8c06e81c905
mkdir -p "$driver_ws/src"
driver_src="$driver_ws/src/oradar_lidar"
if [[ ! -d "$driver_src" ]]; then
  git clone https://github.com/Alliance-Algorithm/oradar_ros2_driver.git "$driver_src"
  git -C "$driver_src" checkout --detach "$driver_ref"
fi
[[ "$(git -C "$driver_src" rev-parse HEAD)" == "$driver_ref" ]] || {
  echo 'Existing driver checkout has a different version; use a new workspace path.'; exit 1;
}
# The pinned source bundles the MS200 SDK. Its original C++14/26 selections
# do not match Jazzy/GCC 13; use the supported C++17 language level.
python3 - "$driver_src" <<'PY'
from pathlib import Path
import re,sys
p=Path(sys.argv[1])/'CMakeLists.txt'
s=p.read_text()
s=re.sub(r'set\(CMAKE_CXX_STANDARD\s+\d+\)', 'set(CMAKE_CXX_STANDARD 17)',s)
p.write_text(s)
p=Path(sys.argv[1])/'sdk/src/ord_lidar_driver.cpp'
s=p.read_text()
old='readData(readbuf, recv_size)'
new='readData(readbuf, recv_size > sizeof(readbuf) ? sizeof(readbuf) : recv_size)'
if old not in s and new not in s:
    raise RuntimeError('Pinned MS200 receive loop changed; review buffer bound patch')
s=s.replace(old,new)
p.write_text(s)
start=s.index('bool OrdlidarDriver::uart_data_find_init_info')
end=s.index('bool OrdlidarDriver::uart_data_handle',start)
region=s[start:end]
if 'return !init_info_flag_;' not in region:
    # The vendor bool parser falls off its end (undefined behavior at -O3).
    closing=region.rfind('}')
    region=region[:closing]+'return !init_info_flag_;\n\t'+region[closing:]
    s=s[:start]+region+s[end:]
    p.write_text(s)
# The reader waits at most 500 ms. Join it before closing the descriptor;
# otherwise shutdown can race FD_SET(-1) and abort the entire driver.
start=s.index('void OrdlidarDriver::Disconnect()')
end=s.index('uint16_t OrdlidarDriver::GetTimestamp()',start)
region=s[start:end]
close_start=region.index('\t\tif (serial_)')
join_start=region.index('\t\tif ((rx_thread_')
reset_start=region.index('\t\tResetFullScanReady();')
if close_start < join_start:
    region=(region[:close_start]+region[join_start:reset_start]
            +region[close_start:join_start]+region[reset_start:])
    s=s[:start]+region+s[end:]
    p.write_text(s)
p=Path(sys.argv[1])/'src/oradar_scan_node.cpp'
s=p.read_text()
grab='      ret = device.GrabFullScanBlocking(scan_data, 1000);'
if '// Reopen the stable device path after loss of scan data.' not in s:
    if s.count(grab) != 1:
        raise RuntimeError('Pinned MS200 scan loop changed; review reconnect patch')
    s=s.replace(grab, '''      // Reopen the stable device path after loss of scan data.
      if (!device.isConnected() && !device.Connect()) {
        sleep(1);
        continue;
      }
'''+grab+'''
      if (!ret) {
        device.Disconnect();
        continue;
      }''')
    p.write_text(s)
PY
cp "$driver_src/package_ros2.xml" "$driver_src/package.xml"
cd "$driver_ws"
colcon build --symlink-install --packages-select oradar_lidar --cmake-args -DBUILD_EXAMPLES=OFF
echo "Source $driver_ws/install/setup.bash before robot bringup."
echo 'Set lidar_dev to the actual MS200 /dev/serial/by-id path; ESP32 uses a separate serial_dev.'
