#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source /opt/kenny_drivers/local_setup.bash
exec "$@"
