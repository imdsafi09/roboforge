#!/usr/bin/env bash
# RoboForge Studio installer for Ubuntu / Debian (per user; sudo only for missing system packages).
#
#   bash install.sh                 install (or upgrade) for this user
#   bash install.sh --uninstall     remove it again (or: bash ~/.local/share/roboforge/uninstall.sh)
#
# What it does:
#   1. finds Python 3.10-3.14 and installs the few system packages the CAD kernel needs (asks first)
#   2. creates a private environment in ~/.local/share/roboforge
#   3. installs RoboForge Studio and its CAD / physics libraries into it
#   4. adds the `roboforge` command (~/.local/bin) and an app-menu launcher
#
# Options:
#   --prefix DIR     install somewhere else (default: ~/.local/share/roboforge)
#   --python EXE     use this Python interpreter
#   --no-desktop     skip the app-menu launcher
#   --yes            answer yes to every question
#   --uninstall      remove RoboForge Studio (add --remove-settings to also delete the stored API key)
set -euo pipefail

APP="RoboForge Studio"
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DATA_HOME="${XDG_DATA_HOME:-$HOME/.local/share}"
PREFIX="$DATA_HOME/roboforge"
BIN_DIR="$HOME/.local/bin"
DESKTOP_FILE="$DATA_HOME/applications/roboforge-studio.desktop"
CONFIG_DIR="${XDG_CONFIG_HOME:-$HOME/.config}/roboforge"
PYTHON=""; DESKTOP=1; YES=0; UNINSTALL=0; REMOVE_SETTINGS=0
# the copy kept inside the install folder acts as the uninstaller
if [ "$(basename "$0")" = "uninstall.sh" ]; then UNINSTALL=1; PREFIX="$SRC"; fi

while [ $# -gt 0 ]; do
  case "$1" in
    --prefix) PREFIX="$2"; shift 2 ;;
    --python) PYTHON="$2"; shift 2 ;;
    --no-desktop) DESKTOP=0; shift ;;
    --yes|-y) YES=1; shift ;;
    --uninstall) UNINSTALL=1; shift ;;
    --remove-settings) REMOVE_SETTINGS=1; shift ;;
    -h|--help) sed -n '2,19p' "$0"; exit 0 ;;
    *) echo "Unknown option: $1 (try --help)"; exit 2 ;;
  esac
done

c_step() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
c_ok()   { printf '\033[1;32m%s\033[0m\n' "$*"; }
fail()   { printf '\n\033[1;31mERROR: %s\033[0m\n' "$*" >&2; exit 1; }
ask() {  # ask "question" -> 0 for yes
  [ "$YES" = 1 ] && return 0
  local a; read -r -p "$1 [Y/n] " a </dev/tty || a=""
  [[ -z "$a" || "$a" =~ ^[yY] ]]
}

# ------------------------------------------------------------------------------------------
if [ "$UNINSTALL" = 1 ]; then
  if [ ! -d "$PREFIX/venv" ] && [ ! -f "$PREFIX/install.info" ]; then
    fail "No RoboForge installation found in $PREFIX"
  fi
  if [ "$YES" != 1 ]; then
    read -r -p "Remove $APP from $PREFIX ? [y/N] " a </dev/tty || a=""
    [[ "$a" =~ ^[yY] ]] || { echo "Cancelled."; exit 0; }
  fi
  pkill -f "$PREFIX/venv/bin/" 2>/dev/null && { echo "Closed the running editor."; sleep 1; } || true
  if [ -L "$BIN_DIR/roboforge" ] && [[ "$(readlink "$BIN_DIR/roboforge")" == "$PREFIX/"* ]]; then
    rm -f "$BIN_DIR/roboforge"; echo "Removed $BIN_DIR/roboforge"
  fi
  if [ -f "$DESKTOP_FILE" ] && grep -q "$PREFIX/" "$DESKTOP_FILE"; then
    rm -f "$DESKTOP_FILE"; echo "Removed $DESKTOP_FILE"
    command -v update-desktop-database >/dev/null && update-desktop-database "$(dirname "$DESKTOP_FILE")" 2>/dev/null || true
  fi
  rm -rf -- "$PREFIX/venv" "$PREFIX/roboforge.png" "$PREFIX/install.info" "$PREFIX/uninstall.sh"
  rmdir -- "$PREFIX" 2>/dev/null || true
  echo "Removed $PREFIX"
  if [ -d "$CONFIG_DIR" ]; then
    if [ "$REMOVE_SETTINGS" = 1 ]; then rm -rf -- "$CONFIG_DIR"; echo "Removed $CONFIG_DIR"
    elif [ "$YES" != 1 ]; then
      read -r -p "Also delete saved settings (stored API key) in $CONFIG_DIR ? [y/N] " a </dev/tty || a=""
      [[ "$a" =~ ^[yY] ]] && { rm -rf -- "$CONFIG_DIR"; echo "Removed $CONFIG_DIR"; }
    fi
  fi
  c_ok "$APP has been uninstalled."
  exit 0
fi

# ------------------------------------------------------------------------------------------
c_ok "$APP installer"
echo "Install folder: $PREFIX"

TARGET=""
if [ -f "$SRC/pyproject.toml" ]; then TARGET="$SRC"
else TARGET="$(ls -1 "$SRC"/roboforge_studio-*.whl 2>/dev/null | sort | tail -n1 || true)"; fi
[ -n "$TARGET" ] || fail "Run this script from the RoboForge folder (pyproject.toml or a roboforge_studio-*.whl must be next to it)."

# --- 1. Python + system packages -----------------------------------------------------------
c_step "Looking for Python 3.10 - 3.14"
pick_python() {
  local c v
  for c in "$PYTHON" python3.12 python3.13 python3.11 python3.10 python3.14 python3; do
    [ -n "$c" ] || continue
    command -v "$c" >/dev/null 2>&1 || continue
    v="$("$c" -c 'import sys;print("%d.%d" % sys.version_info[:2])' 2>/dev/null)" || continue
    case "$v" in 3.10|3.11|3.12|3.13|3.14) PY="$(command -v "$c")"; PYVER="$v"; return 0 ;; esac
  done
  return 1
}
PY=""; PYVER=""
if ! pick_python; then
  if command -v apt-get >/dev/null && ask "No Python 3.10+ found. Install python3 with apt (needs sudo)?"; then
    sudo apt-get update && sudo apt-get install -y python3 python3-venv
    pick_python || true
  fi
  [ -n "$PY" ] || fail "Python 3.10 or newer is needed. On Ubuntu 20.04 use: sudo add-apt-repository ppa:deadsnakes/ppa && sudo apt install python3.12 python3.12-venv"
fi
echo "Using Python $PYVER: $PY"

if command -v dpkg-query >/dev/null && command -v apt-get >/dev/null; then
  c_step "Checking system packages"
  need=()
  # venv support for the chosen interpreter
  "$PY" -c 'import ensurepip, venv' >/dev/null 2>&1 || need+=("python${PYVER}-venv")
  # OpenGL / X libraries used by the CAD kernel's VTK layer (present on desktops, missing on servers / WSL)
  for p in libgl1 libegl1 libglu1-mesa libxrender1 libxext6 libx11-6 libxcursor1 libxft2 libxinerama1 libfontconfig1; do
    dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" && continue
    apt-cache show "$p" >/dev/null 2>&1 && need+=("$p")
  done
  if [ ${#need[@]} -gt 0 ]; then
    echo "Missing: ${need[*]}"
    if ask "Install them with apt (needs sudo)?"; then
      sudo apt-get update && sudo apt-get install -y "${need[@]}"
    else
      echo "Continuing without them; the install may fail."
    fi
  else
    echo "All present."
  fi
fi

# --- 2. private environment ----------------------------------------------------------------
c_step "Creating the app environment"
mkdir -p "$PREFIX"
VENV="$PREFIX/venv"
if [ -x "$VENV/bin/python" ] && ! "$VENV/bin/python" -c 'import sys' >/dev/null 2>&1; then
  echo "Existing environment is broken; recreating it."; rm -rf -- "$VENV"
fi
[ -x "$VENV/bin/python" ] || "$PY" -m venv "$VENV" || fail "Could not create a Python environment (is python${PYVER}-venv installed?)"
VPY="$VENV/bin/python"

# --- 3. packages ---------------------------------------------------------------------------
c_step "Installing $APP and its libraries (first install downloads ~400 MB, takes a few minutes)"
PIP=(--disable-pip-version-check --default-timeout 300 --retries 10)
"$VPY" -m pip install "${PIP[@]}" --upgrade pip
"$VPY" -m pip install "${PIP[@]}" --upgrade "$TARGET" || fail "Package installation failed (see above). Check your internet connection and run the installer again."

c_step "Checking the installation"
"$VPY" -c "import cadquery, mujoco, roboforge.server; print('RoboForge', roboforge.__version__, '- CAD kernel and physics engine OK')" \
  || fail "The libraries installed but do not load. Please report the error shown above."
VERSION="$("$VPY" -c 'import roboforge;print(roboforge.__version__)')"
cp -f "$("$VPY" -c 'import os,roboforge;print(os.path.join(os.path.dirname(roboforge.__file__),"web","icon.png"))')" "$PREFIX/roboforge.png"

# --- 4. command, launcher, uninstaller -----------------------------------------------------
mkdir -p "$BIN_DIR"
ln -sf "$VENV/bin/roboforge" "$BIN_DIR/roboforge"

if [ "$DESKTOP" = 1 ]; then
  mkdir -p "$(dirname "$DESKTOP_FILE")"
  cat > "$DESKTOP_FILE" <<EOF
[Desktop Entry]
Type=Application
Name=$APP
GenericName=Robot CAD
Comment=AI robot CAD with simulation export (URDF, SDF, MJCF, STEP)
Exec="$VENV/bin/roboforge" serve
Icon=$PREFIX/roboforge.png
Terminal=true
Categories=Development;Engineering;Graphics;
Keywords=robot;CAD;URDF;ROS;MuJoCo;Gazebo;
StartupNotify=false
EOF
  chmod +x "$DESKTOP_FILE"
  command -v update-desktop-database >/dev/null && update-desktop-database "$(dirname "$DESKTOP_FILE")" 2>/dev/null || true
fi

cp -f "$SRC/install.sh" "$PREFIX/uninstall.sh"
chmod +x "$PREFIX/uninstall.sh"
printf 'version=%s\nprefix=%s\n' "$VERSION" "$PREFIX" > "$PREFIX/install.info"

echo
c_ok "$APP $VERSION is installed."
echo "  Start it:      app menu > '$APP'   (or run: roboforge serve)"
echo "  AI features:   run  roboforge set-key   once and paste your Claude API key"
echo "  Uninstall:     bash \"$PREFIX/uninstall.sh\""
case ":$PATH:" in
  *":$BIN_DIR:"*) ;;
  *) echo "  Note: $BIN_DIR is not on your PATH yet; log out and back in (or open a new terminal) to use the roboforge command." ;;
esac
