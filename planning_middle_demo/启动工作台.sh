#!/bin/sh
set -eu

script_dir=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' '未找到 python3，请先安装 Python 3。' >&2
    exit 127
fi

cd "$script_dir/.."
exec python3 -X utf8 "$script_dir/workbench_server.py" --open "$@"
