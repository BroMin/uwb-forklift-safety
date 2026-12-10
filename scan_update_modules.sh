#!/bin/sh
set -eu

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) python_command=python ;;
    *) python_command=python3 ;;
esac
exec "$python_command" -B -X utf8 "$script_dir/host/scan_update_modules.py" "$@"
