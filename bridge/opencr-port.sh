# Shared by the bridge launcher and its hardware diagnostic.
resolve_opencr_port() {
    local dev="${1:-/dev}" port="${OPENCR_PORT:-}"
    local boards=("$dev"/serial/by-id/*OpenCR*)
    if [[ -z "$port" ]]; then
        if (( ${#boards[@]} > 1 )); then
            echo "Multiple OpenCR devices found. Set OPENCR_PORT in robot.env." >&2
            return 1
        elif [[ -e "${boards[0]}" ]]; then
            port="${boards[0]}"
        else
            port="$dev/ttyACM0"
        fi
    fi
    if [[ "$port" -ef "$dev/esp32" || "$port" -ef "${ESP_SERVO_PORT:-$dev/esp32}" ]]; then
        echo "OpenCR port $port points to the servo ESP. Check OPENCR_PORT." >&2
        return 1
    fi
    export OPENCR_PORT="$port"
}
