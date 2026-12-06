#!/bin/bash
# Builds the C++ programs on the Ubuntu host.
#   ./build.sh              receiver + logger
#   ./build.sh receiver     only frame_receiver   -> receiver/build/frame_receiver
#   ./build.sh logger       only franka_logger    -> logger/build/franka_logger   (needs libfranka)
# Extra cmake arguments for libfranka go after the target, e.g.  ./build.sh logger -DFranka_DIR=/path/to/lib/cmake/Franka
set -e
cd "$(dirname "$0")"
what=${1:-all}
shift || true

build_receiver() {
    local qm=""
    for c in qmake qmake-qt5 qmake6; do command -v "$c" >/dev/null 2>&1 && { qm=$c; break; }; done
    [ -n "$qm" ] || { echo "qmake not found: sudo apt install qtbase5-dev qt5-qmake build-essential"; exit 1; }
    mkdir -p receiver/build
    (cd receiver/build && $qm ../frame_receiver.pro && make -j"$(nproc)")
    echo "built receiver/build/frame_receiver"
}
build_cmake() {   # $1 = folder
    mkdir -p "$1/build"
    (cd "$1/build" && cmake .. "${@:2}" && make -j"$(nproc)")
    echo "built in $1/build"
}
case "$what" in
    receiver)    build_receiver ;;
    logger)      build_cmake logger "$@" ;;
    all)         build_receiver; build_cmake logger "$@" ;;
    *) echo "usage: $0 [receiver|logger|all]"; exit 1 ;;
esac
