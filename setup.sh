#!/bin/sh
set -eu

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
venv="$script_dir/.venv"
case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*)
        python_command="$venv/Scripts/python.exe"
        base_python=python
        ;;
    *)
        python_command="$venv/bin/python"
        base_python=python3
        ;;
esac

if [ ! -x "$python_command" ]; then
    if [ -f "$venv/pyvenv.cfg" ]; then
        printf '%s\n' 'The existing .venv has no Python for this OS. Move it aside and rerun setup.' >&2
        exit 1
    fi
    "$base_python" -m venv "$venv"
fi
"$python_command" -m pip install -r "$script_dir/requirements.txt"
