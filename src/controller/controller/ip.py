#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import yaml
import os
from rclpy.executors import MultiThreadedExecutor
from controller_api.msg import StringList,MsgTrans
from controller_api.srv import NodeControl
from std_msgs.msg import String,Float64,Bool
from rclpy.qos import QoSProfile, DurabilityPolicy
import asyncio
import itertools
import statistics
import time
import psutil
import pulp
import numpy as np
from lifecycle_msgs.srv import GetState
from multiprocessing import Process,set_start_method
import signal


#Adding a dissimilarity constraint
def add_xor_constraint(prob, a, b, result):

    if isinstance(a, int) and isinstance(b, pulp.LpVariable):
        if a == 0:
            prob += result == b
        else:  # a == 1
            prob += result == 1 - b
    elif isinstance(a, pulp.LpVariable) and isinstance(b, int):
        if b == 0:
            prob += result == a
        else:  # b == 1
            prob += result == 1 - a
    elif isinstance(a, pulp.LpVariable) and isinstance(b, pulp.LpVariable):
        prob += result >= a - b
        prob += result >= b - a
        prob += result <= a + b
        prob += result <= 2 - (a + b)
    else:
        raise ValueError("a and b should be either an integer (0 or 1) or LpVariable")


#Adding communication time constraints
def add_tau_constraint(prob,a,et_etl,b,et_lte,xor,result):
    M = 1e6
    prob += result <= M * xor  # z_i <= M * y_i
    prob += result <= a * et_lte + b * et_etl
    prob += result >= a * et_lte + b * et_etl - M * (1 - xor)

#The objective function,x denotes the set of critical paths
def objective_function(vir_node_deployment,xor_result,critical_path,v_et,ct_same,tau_result):

    return pulp.lpSum([v_et[i][0]*(1-vir_node_deployment[i])
                + v_et[i][1]*(vir_node_deployment[i]) for i in critical_path]) + \
            pulp.lpSum( [(1-xor_result[i])*ct_same[critical_path[i]][critical_path[i + 1]]+  tau_result[i]
                         for i in range(len(critical_path)-1)])



