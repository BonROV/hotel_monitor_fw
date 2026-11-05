# Source this to get the ESP-IDF v5.5.1 environment with its Python 3.12 virtualenv.
# Usage: source tools/env.sh
export IDF_PATH="${IDF_PATH:-$HOME/esp/esp-idf-v5.5.1}"
export IDF_PYTHON_ENV_PATH="${IDF_PYTHON_ENV_PATH:-$HOME/.espressif/python_env/idf5.5_py3.12_env}"
export PATH="/opt/homebrew/opt/python@3.12/libexec/bin:$PATH"
# shellcheck disable=SC1091
source "$IDF_PATH/export.sh"
