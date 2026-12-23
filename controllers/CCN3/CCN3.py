#!/usr/bin/env python3
import os, sys
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from controller import Robot
from stage2_common.crazyflie_swarm import run_swarm_agent

if __name__ == "__main__":
    run_swarm_agent(Robot())
