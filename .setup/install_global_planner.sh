#! /bin/bash

SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
# requirement_python.txt 를 먼저 설치할 것 (quadprog==0.1.13 포함).
# --no-deps: 이 패키지가 강제하는 quadprog==0.1.7 (Python 3.10에서 깨짐) 을 끌어오지 않게 한다.
pip3 install --no-deps trajectory-planning-helpers==0.79

cd $SCRIPT_DIR && pip3 install -e ../planner/global_planner/global_planner/global_racetrajectory_optimization/