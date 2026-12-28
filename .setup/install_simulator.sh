#! /bin/bash

SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
WS_DIR=$(readlink -f "$SCRIPT_DIR/../../..")   # should end up in the workspace dir

# Install the dependencies first:
#   xargs sudo apt-get install -y < requirement_linux.txt
#   pip3 install -r requirement_python.txt

# setup f1tenth_gym
cd $SCRIPT_DIR && pip3 install -e ../base_system/f110_simulator/f1tenth_gym/
