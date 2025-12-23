#!/usr/bin/env bash

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

export ZEPHYR_TOOLCHAIN_VARIANT="${ZEPHYR_TOOLCHAIN_VARIANT:-zephyr}"
export ZEPHYR_SDK_INSTALL_DIR="${ZEPHYR_SDK_INSTALL_DIR:-${WORKSPACE_DIR}/zephyr-sdk-0.16.5}"

if [[ -z "${ZEPHYR_MODULES:-}" ]]; then
    if command -v west >/dev/null 2>&1; then
        mapfile -t _west_projects < <(west list --format={abspath})
        declare -a _modules=()
        for project_path in "${_west_projects[@]}"; do
            [[ -z "${project_path}" ]] && continue
            [[ "${project_path}" == "${WORKSPACE_DIR}" ]] && continue
            _modules+=("${project_path}")
        done
        if [[ ${#_modules[@]} -gt 0 ]]; then
            _old_ifs="${IFS}"
            IFS=';'
            export ZEPHYR_MODULES="${_modules[*]}"
            IFS="${_old_ifs}"
        fi
    else
        echo "warning: west not found in PATH; ZEPHYR_MODULES not adjusted" >&2
    fi
fi

echo "Environment configured for CANnectivity workspace at ${WORKSPACE_DIR}"
