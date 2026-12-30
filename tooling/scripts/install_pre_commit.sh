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
install_if_missing "pip3" "sudo apt-get install -y python3-pip" "source $HOME/.profile"
install_if_missing "pre-commit" "pip3 install pre-commit"

# Install system packages we use in our pre-commit hooks
install_if_missing "cppcheck" "sudo apt-get install -y cppcheck"
install_if_missing "xmllint" "sudo apt-get install -y libxml2-utils"
install_if_missing "ruby" "sudo apt-get install -y ruby-full"
if ! command_exists "docker"; then
  echo "Please install Docker to lint Dockerfiles, or skip this hook with SKIP=hadolint-docker."
fi

# Enable pre-commit for wavemap
pushd "$(dirname "$0")/../../" >> /dev/null || exit 1 # Enter wavemap's home directory
echo "Enabling pre-commit for wavemap"
pre-commit install --install-hooks
popd >> /dev/null || exit 1
