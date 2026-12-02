#!/usr/bin/env bash
# One-command setup of the TrashLocalisation workspace (sim + edgetrash).
# Needs: Ubuntu 22.04, ROS2 Humble.
# Safe to re-run: every step skips what is already done. Only the apt step asks for sudo.
set -euo pipefail

REPO=$(cd "$(dirname "$0")/.." && pwd)
# Our own workspace: the course labs use ~/ros2_ws, and a shared one mixes their builds with ours (problems.md)
WS=${WS:-$HOME/trash_ws}
VENV=$WS/.venv
# EdgeTrash next to this repo, but never inside a workspace's src/: colcon would scan its venvs.
case "$REPO" in
  */src/*) EDGETRASH_DIR=${EDGETRASH_DIR:-$HOME/EdgeTrash} ;;
  *) EDGETRASH_DIR=${EDGETRASH_DIR:-$(dirname "$REPO")/EdgeTrash} ;;
esac

# Pinned commits. Bump them on purpose, in their own commit.
EDGETRASH_PIN=19986b66fa12f7b4f13694974643b87335b491d3  # benchmark-kit: edgetrash lib + models/manifest.yaml
# The pin survives only if EdgeTrash PR #46 is merged with a merge commit (a squash drops this commit)
MODEL_RELEASE=models-v1                                  # EdgeTrash release with the ONNX file + SHA256SUMS
SOURCES=(  # url  commit  folder in $WS/src
  "https://github.com/ROBOTIS-GIT/DynamixelSDK.git 59abd67d1f16a199cf0c8608231aee6bb63a57f3 DynamixelSDK"
  "https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git cdee60f7618b9ed2f85f65259c0f96e3f02b1c55 turtlebot3_msgs"
  "https://github.com/ROBOTIS-GIT/turtlebot3.git 90a68bd2e3c61c12966779da89d8eeaec82730e9 turtlebot3"
  "https://github.com/gerald-rocher/Turtlebot3.git cb2a91bc95d5acc4f2676806bf61625068b1f582 Turtlebot3"
)
# The professor's list (his README) + what our packages need.
APT=(
  git curl build-essential python3-venv python3-colcon-common-extensions
  ros-humble-rmw-cyclonedds-cpp ros-humble-ros-gz
  ros-humble-cartographer ros-humble-cartographer-ros ros-humble-navigation2 ros-humble-nav2-bringup
  ros-humble-vision-msgs
)

say() { printf '\n== %s\n' "$*"; }
apt_install() {  # right after boot apt-daily/unattended-upgrades hold apt's locks: wait instead of failing (problems.md)
  local i
  for i in 1 2 3 4 5 6; do  # apt-get update doesn't wait for its lock, even with Lock::Timeout (tested)
    sudo apt-get update && break
    [ "$i" = 6 ] && return 1
    echo "apt-get update failed, maybe another apt is running: retrying in 20 s"; sleep 20
  done
  sudo apt-get -o DPkg::Lock::Timeout=600 install -y "$@"
}

case "$WS" in *" "*) echo "WS='$WS' has a space: ROS nodes can't start from there (problems.md). Use a path without spaces."; exit 1 ;; esac
[ -f /opt/ros/humble/setup.bash ] || { echo "ROS2 Humble not found: install it first (professor's README)."; exit 1; }

say "apt packages"
missing=()
for p in "${APT[@]}"; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || missing+=("$p")
done
if [ ${#missing[@]} -gt 0 ]; then
  apt_install "${missing[@]}"
else
  echo "all installed"
fi

say "source repos in $WS/src"
mkdir -p "$WS/src"
for s in "${SOURCES[@]}"; do
  read -r url sha dir <<<"$s"
  [ -d "$WS/src/$dir/.git" ] || git clone -q "$url" "$WS/src/$dir"
  git -C "$WS/src/$dir" cat-file -e "$sha^{commit}" 2>/dev/null || git -C "$WS/src/$dir" fetch -q origin
  git -C "$WS/src/$dir" -c advice.detachedHead=false checkout -q "$sha"
  echo "$dir @ ${sha:0:7}"
done
case "$REPO" in
  "$WS"/src/*) ;;
  *) link=$WS/src/TrashLocalisation
     if [ -L "$link" ] || [ ! -e "$link" ]; then  # our link: point it at the clone running this script
       ln -sfn "$REPO" "$link" && echo "TrashLocalisation linked from $REPO"
     else
       echo "WARNING: $link is a clone, not $REPO. That one gets built."
     fi ;;
esac

say "EdgeTrash in $EDGETRASH_DIR"
edgetrash() { git -C "$EDGETRASH_DIR" "$@"; }
if [ ! -d "$EDGETRASH_DIR/.git" ]; then
  git clone -q https://github.com/TrashRobotEdge/EdgeTrash.git "$EDGETRASH_DIR"
  edgetrash checkout -q --detach  # moved to the pin just below
fi
if ! edgetrash symbolic-ref -q HEAD >/dev/null; then  # detached = a pin from this script, maybe an older one
  edgetrash cat-file -e "$EDGETRASH_PIN^{commit}" 2>/dev/null || edgetrash fetch -q origin
  edgetrash -c advice.detachedHead=false checkout -q "$EDGETRASH_PIN"
  echo "EdgeTrash @ ${EDGETRASH_PIN:0:7}"
elif ! edgetrash merge-base --is-ancestor "$EDGETRASH_PIN" HEAD; then
  echo "Your EdgeTrash branch doesn't contain ${EDGETRASH_PIN:0:7}. Pull main into it, then re-run."
  exit 1
fi

say "Python venv $VENV (system packages visible, so rclpy works)"
[ -x "$VENV/bin/pip" ] || python3 -m venv --system-site-packages "$VENV"  # bin/pip: a run stopped mid-venv leaves one without it
touch "$VENV/COLCON_IGNORE"
"$VENV/bin/pip" install -q pip==26.3  # Ubuntu's pip 22.0.2 can't do editable installs of EdgeTrash (problems.md)
"$VENV/bin/pip" install -q -e "$EDGETRASH_DIR[onnx,dev]"

say "model files ($MODEL_RELEASE)"
FILES=$EDGETRASH_DIR/models/files
if (cd "$FILES" 2>/dev/null && sha256sum -c --quiet SHA256SUMS >/dev/null 2>&1); then
  echo "already there, checksums ok"
else  # public release: curl, no gh (problems.md). Via a temp dir, so a failed download leaves nothing behind
  tmp=$(mktemp -d)
  url=https://github.com/TrashRobotEdge/EdgeTrash/releases/download/$MODEL_RELEASE
  curl -fsSL --retry 3 "$url/SHA256SUMS" -o "$tmp/SHA256SUMS"
  for f in $(awk '{print $2}' "$tmp/SHA256SUMS"); do curl -fL --retry 3 "$url/$f" -o "$tmp/$f"; done
  (cd "$tmp" && sha256sum -c SHA256SUMS)
  mkdir -p "$FILES" && mv "$tmp"/* "$FILES"/ && rmdir "$tmp"
fi

say "build (python -m colcon, so our nodes run with the venv's python)"
set +u  # ROS setup scripts read unset variables
# Build on ROS only: colcon writes any workspace sourced in this shell (e.g. the labs') into our install/setup.bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source "$VENV/bin/activate"
set -u
(cd "$WS" && python -m colcon build --symlink-install)

say "pre-commit hooks"
(cd "$REPO" && "$VENV/bin/pre-commit" install)

say "~/.bashrc"
touch ~/.bashrc
add_line() {  # pattern line: append line unless a line matching pattern exists
  grep -q -- "$1" ~/.bashrc || { echo "$2" >>~/.bashrc; echo "added: $2"; }
}
add_var() {  # name value: append the export, or warn if ~/.bashrc sets another value (the last one wins)
  local last
  last=$({ grep -E "^\s*export $1=" ~/.bashrc || true; } | tail -1 | sed -E 's/^\s*//; s/["'\'']//g')
  if [ -z "$last" ]; then
    echo "export $1=$2" >>~/.bashrc && echo "added: export $1=$2"
  elif [ "$last" != "export $1=$2" ]; then
    echo "WARNING: ~/.bashrc has '$last', we need $2. Fix it by hand."
  fi
}
add_line "/opt/ros/humble/setup.bash" "source /opt/ros/humble/setup.bash"
add_var RMW_IMPLEMENTATION rmw_cyclonedds_cpp
add_line "${WS#"$HOME"/}/install/setup.bash" "source $WS/install/setup.bash"
add_var TURTLEBOT3_MODEL burger
add_var PROJECT_MODEL turtlebot3_burger_oak_d_pro
# Another workspace (e.g. the labs' ~/turtlebot3_ws) has its own turtlebot3 packages, which hide our pinned ones
others=$(grep -nE '^\s*(source|\.)\s+\S*/install/(local_)?setup\.(bash|sh)' ~/.bashrc | grep -v "${WS#"$HOME"/}/install/" || true)
[ -z "$others" ] || printf 'WARNING: ~/.bashrc sources another workspace. Comment these lines out:\n%s\n' "$others"

say "done. Open a new shell, then see README > Run."
