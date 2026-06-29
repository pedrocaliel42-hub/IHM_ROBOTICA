#!/usr/bin/env bash

set -u

APP_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PYTHON="$APP_DIR/.venv-linux/bin/python"
PID_FILE="${XDG_RUNTIME_DIR:-/tmp}/ihm_robotica.pid"
LOG_FILE="$APP_DIR/ihm_robotica.log"

show_message() {
    if command -v kdialog >/dev/null 2>&1; then
        kdialog --passivepopup "$1" 5
    fi
}

if [[ ! -x "$PYTHON" ]]; then
    message="Ambiente Linux não encontrado: $PYTHON"
    show_message "$message"
    printf '%s\n' "$message" >&2
    exit 1
fi

if [[ -f "$PID_FILE" ]]; then
    existing_pid="$(<"$PID_FILE")"
    if [[ "$existing_pid" =~ ^[0-9]+$ ]] &&
       kill -0 "$existing_pid" 2>/dev/null; then
        show_message "A IHM já está aberta."
        exit 0
    fi
    rm -f "$PID_FILE"
fi

cd "$APP_DIR" || exit 1
show_message "IHM Robótica iniciada."
printf '%s\n' "$$" >"$PID_FILE"

exec "$PYTHON" "$APP_DIR/main.py" >>"$LOG_FILE" 2>&1
