#!/bin/bash

set -eo pipefail

command_exists() {
  command -v "$1" &>/dev/null
  return_value="$?"
  [ "$return_value" -eq 0 ]
}

install_if_missing() {
  if command_exists "$1"; then
    echo "Required command '$1' already available."
  else
    first_arg=$1
    shift
    echo "Required command '$first_arg' is not yet available. Installing..."
    for cmd in "$@"; do
      echo "--executing: '$cmd'"
      $cmd
    done
  fi
}

# Install pre-commit
install_if_missing "pipx" "sudo apt-get install -y pipx"
install_if_missing "pre-commit" "pipx install pre-commit"
export PATH="$PATH:$HOME/.local/bin" # In case pipx's default directory isn't on the PATH yet

# Install system packages we use in our pre-commit hooks
if ! command_exists "docker"; then
  echo "Please install Docker to lint Dockerfiles, or skip this hook with SKIP=hadolint-docker."
fi

# Enable pre-commit for wavemap
pushd "$(dirname "$0")/../../" >> /dev/null || exit 1 # Enter wavemap's home directory
echo "Enabling pre-commit for wavemap"
pre-commit install --install-hooks
popd >> /dev/null || exit 1
