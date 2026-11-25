#!/usr/bin/env bash
stepit_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
export LD_LIBRARY_PATH="${stepit_root}/extern/nn_runtime/onnxruntime-linux-x64-1.24.3/lib${LD_LIBRARY_PATH:+:
    ${LD_LIBRARY_PATH}}"
