# Sourced, never executed: the ROS environment of every evaluation subprocess that needs ROS
# (bag recorder, sim watch, frame saver, parameter dumps, manifest, bag extraction).
#
#   source tools/final_evaluation/ros_env.sh WORKSPACE_ROOT
#
# install/setup.bash reads unset variables (COLCON_TRACE, ...), which aborts a shell running
# with `set -u` (first pilot, 2026-12-06: every recorder exited before the stack started).
# Nounset is therefore disabled only while the workspace setup is sourced and restored
# afterwards to exactly its previous state. The communication settings equal the
# non-parallel settings of start_parking_demo.sh, which the robot stack applies itself.
__fe_ws=${1:?usage: source ros_env.sh WORKSPACE_ROOT}
case $- in *u*) __fe_nounset=1 ;; *) __fe_nounset=0 ;; esac
set +u
# shellcheck disable=SC1091
source "$__fe_ws/install/setup.bash"
__fe_rc=$?
if [ "$__fe_nounset" = 1 ]; then set -u; fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI="file://$__fe_ws/install/ridgeback_autonomy/share/ridgeback_autonomy/config/parking_demo_cyclonedds.xml"
export GZ_PARTITION="ridgeback-parking-$(id -u)-83" GZ_IP=127.0.0.1
unset __fe_ws __fe_nounset
# A failed workspace setup fails the caller (`eval "$ROS_ENV" || exit 97`).
return "$__fe_rc"
