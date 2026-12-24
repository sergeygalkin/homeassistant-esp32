#!/usr/bin/env bash
# Build, flash and monitor the Zigbee CO2 sensor (ESP32-H2) with arduino-cli.
set -euo pipefail

SKETCH_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAUD=115200

PORT="${PORT:-}"
ZIGBEE_MODE="${ZIGBEE_MODE:-ed}"
INCREMENTAL=0
CMD=""

usage() {
  cat <<EOF
Usage: $(basename "$0") [options] <command>

Commands:
  build      Compile the sketch
  flash      Compile and upload
  monitor    Open the serial monitor (Ctrl-C to exit)
  all        Compile, upload, then open the serial monitor
  ports      List serial ports

Options:
  -p, --port PORT   Serial port (default: auto-detect, or \$PORT)
  -m, --mode MODE   Zigbee role: ed (end device, default) or zczr (router),
                    or \$ZIGBEE_MODE
  -i, --incremental Reuse the previous build folder (faster). Off by default:
                    arduino-cli 1.6.x can hang at "Detecting libraries
                    used..." when it rebuilds into an existing build folder.
  -h, --help        Show this help

Environment:
  ARDUINO_CLI       Path to arduino-cli (default: from PATH, then the one
                    bundled with Arduino IDE)
  FQBN              Full board string; overrides --mode

Examples:
  $(basename "$0") build
  $(basename "$0") flash
  $(basename "$0") all -p /dev/cu.usbmodem101
  $(basename "$0") flash -m zczr
EOF
}

# ---------- Progress messages ----------
info() { echo "$*"; }
ok()   { echo "✅ $*"; }

die() {
  echo "❌ Error: $*" >&2
  exit 1
}

# Elapsed time since $1 (a value of $SECONDS), e.g. "1m 05s".
elapsed() {
  local s=$((SECONDS - $1))
  if [ "$s" -ge 60 ]; then
    printf '%dm %02ds' $((s / 60)) $((s % 60))
  else
    printf '%ds' "$s"
  fi
}

need_arg() {
  [ $# -ge 2 ] || die "option $1 needs a value"
}

while [ $# -gt 0 ]; do
  case "$1" in
    -p|--port)  need_arg "$@"; PORT="$2"; shift 2 ;;
    -m|--mode)  need_arg "$@"; ZIGBEE_MODE="$2"; shift 2 ;;
    -i|--incremental) INCREMENTAL=1; shift ;;
    -h|--help)  usage; exit 0 ;;
    -*)         die "unknown option: $1 (see --help)" ;;
    *)
      [ -z "$CMD" ] || die "more than one command given: $CMD, $1"
      CMD="$1"; shift ;;
  esac
done

[ -n "$CMD" ] || { usage; exit 1; }

case "$ZIGBEE_MODE" in
  ed|zczr) ;;
  *) die "unknown Zigbee mode: $ZIGBEE_MODE (use ed or zczr)" ;;
esac

# Same options as in the Arduino IDE Tools menu (see README).
FQBN="${FQBN:-esp32:esp32:esp32h2:UploadSpeed=115200,CDCOnBoot=cdc,FlashFreq=64,FlashMode=qio,FlashSize=4M,PartitionScheme=zigbee,DebugLevel=none,EraseFlash=none,JTAGAdapter=builtin,ZigbeeMode=$ZIGBEE_MODE}"

# ---------- arduino-cli ----------
CLI=()
find_cli() {
  local ide_cli="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
  local ide_cfg="$HOME/.arduinoIDE/arduino-cli.yaml"

  if [ -n "${ARDUINO_CLI:-}" ]; then
    [ -x "$ARDUINO_CLI" ] || die "ARDUINO_CLI is not executable: $ARDUINO_CLI"
    CLI=("$ARDUINO_CLI")
  elif command -v arduino-cli >/dev/null 2>&1; then
    CLI=(arduino-cli)
  elif [ -x "$ide_cli" ]; then
    CLI=("$ide_cli")
    if [ -f "$ide_cfg" ]; then
      CLI+=(--config-file "$ide_cfg")
    fi
  else
    die "arduino-cli not found. Install it (brew install arduino-cli) or set ARDUINO_CLI."
  fi
  info "🔧 Using ${CLI[0]}"
}

# ---------- Serial port ----------
detect_port() {
  if [ -n "$PORT" ]; then
    info "🔌 Using port $PORT"
    return 0
  fi

  info "🔍 Looking for the board..."
  local found=() p
  for p in /dev/cu.usbmodem* /dev/ttyACM*; do
    if [ -e "$p" ]; then
      found+=("$p")
    fi
  done

  case "${#found[@]}" in
    0) die "no serial port found; connect the board or pass -p PORT" ;;
    1) PORT="${found[0]}"; info "🔌 Found port $PORT" ;;
    *) die "several serial ports found (${found[*]}); pass -p PORT" ;;
  esac
}

# ---------- Commands ----------
compile() {
  local args=(compile --fqbn "$FQBN")
  local started=$SECONDS

  if [ "$INCREMENTAL" -eq 1 ]; then
    info "♻️  Incremental build: if nothing happens for a minute, press Ctrl-C and run without -i"
  else
    args+=(--clean)
    info "🧹 Clean build"
  fi
  info "🔨 Building $(basename "$SKETCH_DIR") (Zigbee mode: $ZIGBEE_MODE)... this takes about a minute"
  "${CLI[@]}" "${args[@]}" "$SKETCH_DIR" || die "build failed after $(elapsed "$started")"
  ok "Build finished in $(elapsed "$started")"
}

upload() {
  local started=$SECONDS

  info "🚀 Flashing to $PORT..."
  "${CLI[@]}" upload --fqbn "$FQBN" -p "$PORT" "$SKETCH_DIR" \
    || die "flashing failed. Close other serial monitors; if it cannot connect, hold BOOT, tap RESET, release BOOT and retry."
  ok "Flashed in $(elapsed "$started")"
}

monitor() {
  info "📟 Serial monitor on $PORT at $BAUD baud (Ctrl-C to exit)"
  "${CLI[@]}" monitor -p "$PORT" -c "baudrate=$BAUD"
}

find_cli

case "$CMD" in
  build)
    compile
    ;;
  flash)
    detect_port
    compile
    upload
    ok "Done 🎉"
    ;;
  monitor)
    detect_port
    monitor
    ;;
  all)
    detect_port
    compile
    upload
    info "⏳ Waiting for the board to restart..."
    sleep 2  # the USB serial port re-appears after the board resets
    monitor
    ;;
  ports)
    info "🔍 Serial ports:"
    "${CLI[@]}" board list
    ;;
  *)
    die "unknown command: $CMD (see --help)"
    ;;
esac
