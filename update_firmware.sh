#!/bin/sh
set -eu

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) python_command="$script_dir/.venv/Scripts/python.exe" ;;
    *) python_command="$script_dir/.venv/bin/python" ;;
esac
if [ ! -x "$python_command" ]; then
    printf '%s\n' 'Project virtual environment is missing. Run setup.sh first.' >&2
    exit 1
fi
exec "$python_command" -B -X utf8 "$script_dir/firmware/update_firmware.py" "$@"
