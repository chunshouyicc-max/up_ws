UP_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export UP_WS
source /opt/ros/jazzy/setup.bash
_g="$UP_WS/.deps/gtsam/opt/ros/jazzy"
export CMAKE_PREFIX_PATH="$_g:$UP_WS/.deps/prefix:${CMAKE_PREFIX_PATH:-}"
export CPLUS_INCLUDE_PATH="$UP_WS/.deps/prefix/include:$_g/include${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}"
export LD_LIBRARY_PATH="$_g/lib/x86_64-linux-gnu:$_g/lib:${LD_LIBRARY_PATH:-}"
unset _g
if [[ -f "$UP_WS/install/local_setup.bash" ]]; then source "$UP_WS/install/local_setup.bash"; fi
