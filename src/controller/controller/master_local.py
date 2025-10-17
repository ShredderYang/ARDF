#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import yaml
import os
from controller_api.msg import MsgTrans
from controller_api.srv import NodeControl,LRdata
from std_msgs.msg import Float64
from rclpy.qos import QoSProfile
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
import sys
from statistics import mean
import json
#-----------------------
import subprocess
sys.path.append('src/controller/controller')
from base import read_node_yaml_file,read_topic_yaml_file,find_different_indices
from ip import add_xor_constraint,add_tau_constraint,objective_function
from linear_regression import calculate_slope_intercept,predict_y
from rosidl_runtime_py import message_to_csv
from rclpy.callback_groups import ReentrantCallbackGroup

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,  
            reliability=ReliabilityPolicy.RELIABLE  
        )

#Find actual nodes based on virtual nodes
def get_act_node(vir_node,mapping_table):
    for i, row in enumerate(mapping_table):
        if vir_node in row:
            return i

#Remove 10% of the maximum and minimum values and take the average value
def trim_and_average(data):
    sorted_data = sorted(data)

    n = len(sorted_data)
    trim_count = int(n * 0.1)  # Remove 10% of the minimum value and 10% of the maximum value.

    # Remove the minimum and maximum values
    trimmed_data = sorted_data[trim_count : n - trim_count]

    # Calculate the average of the remaining data
    if not trimmed_data:
        raise ValueError("After removing the minimum and maximum values, the list is empty")

    average = sum(trimmed_data) / len(trimmed_data)
    return average



#--------------------------------------------------
#Functions related to CPU utilization collection
#Capture idle CPU utilization
def get_idle_cpu_usage():
    try:
        while True:
            cpu_times = psutil.cpu_times_percent(interval=1)
            idle_percent = cpu_times.idle  
            return idle_percent
    except KeyboardInterrupt:
        print("Monitoring stopped.")

#Capture free memory
def get_idle_mem_usage():
    try:
        while True:
            mem_info = psutil.virtual_memory()
            idle_percent = round(mem_info.available / 1024 / 1024 ,2)
            return idle_percent
    except KeyboardInterrupt:
        print("Monitoring stopped.")



#Get the CPU utilization of the process
def get_process_cpu_usage(pid):
    try:
        process = psutil.Process(pid)
        cpu_percent = process.cpu_percent(interval=1)
        return cpu_percent
            # print(f"Process {pid} CPU Usage: {cpu_percent}%")
    except psutil.NoSuchProcess:
        print(f"Process {pid} not found.")
    except KeyboardInterrupt:
        print("Monitoring stopped.")

#data reading
def read_list_from_file(file_path):
    with open(file_path, 'r', encoding='utf-8') as file:
        loaded_list = json.load(file)
    return loaded_list


def read_data_to_list(file_path):
    data_list = []

    with open(file_path, 'r') as file:
        for line in file:
            parts = line.strip().split(',')
            if len(parts) >= 2:
                index = int(parts[0])
                value = float(parts[1])
                if index >= len(data_list):
                    data_list.extend([None] * (index - len(data_list) + 1))
                data_list[index] = round(value,2)

    return data_list


class Master_local(Node):
    def __init__(self, name):
        super().__init__(name)  
        cb_group=ReentrantCallbackGroup()  #As soon as a callback is generated, it is executed.
        #-----------------
        #Read ROS application information data
        #Device Dependent Nodes
        self.dd_nodes,self.dd_classes,self.dd_files,self.dd_packages,self.dd_node_num,self.dd_vir=self.read_device_depengency_nodes()
        #General Purpose Computing Node
        self.ndd_nodes,self.ndd_classes,self.ndd_files,self.ndd_packages,self.ndd_node_num,self.ndd_vir=self.read_non_device_depengency_nodes()
        #Merge nodes, update list according to node number, index is the number of the node.
        self.nodes=self.update_nodes_list(self.dd_nodes+self.ndd_nodes,self.dd_node_num+self.ndd_node_num)
        #Merge package names, update packages based on node numbers
        self.packages=self.update_nodes_list(self.dd_packages+self.ndd_packages,self.dd_node_num+self.ndd_node_num)
        #Updating the ordering of the mapping table
        self.mapping=self.update_mapping_table(self.dd_vir+self.ndd_vir,self.dd_node_num+self.ndd_node_num)
        #Get Topics
        self.topic=self.read_comm_nodes()
        #General purpose computing node index
        self.ndd_index=self.get_ndd_nodes_index()


        #----------------------------------
        #Create, get the required variables
        #Record the number of virtual nodes
        self.vir_V=max(itertools.chain.from_iterable(self.mapping))+1
        self.get_logger().info(f'vir V:{str(self.vir_V)}')
        #Actual number of nodes
        self.act_V=len(self.nodes)
        #Record execution time according to the number of virtual nodes
        #The et  list is used to store the wrong raw data and update the local execution time et_local and the edge execution time et_edge.
        self.et=[[] for _ in range(self.vir_V)]
        self.et_local=[0 for _ in range(self.vir_V)]
        self.et_edge=[0 for _ in range(self.vir_V)]
        #v_et execution time matrix, element 0 indicates local execution time, element 1 indicates edge execution time
        self.v_et=[[0 for _ in range(2)] for _ in range(self.vir_V)]
        #Create a data matrix for communication, use it to store the data, then take the mean value and put it into the following matrix
        #communication time
        self.ct=[[[] for _ in range(self.vir_V) ] for _ in range(self.vir_V)]
        #Communication data size
        #Provisional records
        self.cs=[[[] for _ in range(self.vir_V)] for _ in range(self.vir_V)]
        #long term record
        self.ct_size=[[0 for _ in range(self.vir_V)] for _ in range(self.vir_V)]
        #Create a communication time adjacency matrix representing data from the same device and data from different devices, respectively
        self.ct_same=[[ 0 for _ in range(self.vir_V)] for _ in range(self.vir_V)]
        self.ct_ltoe=[[ 0 for _ in range(self.vir_V)] for _ in range(self.vir_V)]
        self.ct_etol=[[ 0 for _ in range(self.vir_V)] for _ in range(self.vir_V)]
        #Virtual node deployment
        self.vir_node_deployment=[-1 for _ in range(self.vir_V)]
        self.vir_node_deployment_now=[-1 for _ in range(self.vir_V)]
        #Documentation of the deployment of general-purpose computing nodes
        self.ndd_deployment=[-1 for _ in range(len(self.ndd_nodes))]

        #CPU utilization
        #IDLE CPU utilization
        self.idle_cpu=0
        self.process_cpu_usage=[ 0 for _ in range(len(self.nodes))]
        self.idle_mem=0
        self.process_mem_usage=[ 0 for _ in range(len(self.nodes))]

        #-------------------------------
        #Creating subscribers based on topics is used to capture communication time
        self.ct_sub=self.create_ct_sub()
        #Creating Execution Time Subscribers
        self.et_sub=self.create_et_sub()

        #Update the node task list for tasks, based on the topic
        #Pre-task table predecessors and post-task table successors
        self.predecessors,self.successors=self.get_predecessors_and_successors()


        #--------------------------------------------------
        #Variables related to process startup
        #Create processes
        self.dd_process=[None for _ in range(len(self.dd_nodes))]
        self.ndd_process=[None for _ in range(len(self.ndd_nodes))]
        #Create Node Execution Flag Bit,0 means execute at local end,1 means execute at edge end.
        self.is_executed=[-1 for _ in range(self.act_V)]

        #--------------------------------------------------
        #Programs related to double-ended communication
        #Controlling the startup of edge-side nodes
        self.node_control_client=self.create_client(NodeControl,'node_control')
        #Used to capture double-ended communication time for linear programming
        self.LRdata_client=self.create_client(LRdata,'LR_data',callback_group=cb_group)

        #---------------------------------------------------------------
        #Preparing data for linear programming
        self.size_lte=[]
        self.size_etl=[]
        self.time_lte=[]
        self.time_etl=[]
        self.NDD=None

    def current_time(self):
        time=self.get_clock().now()
        return time.seconds_nanoseconds()[0]+time.seconds_nanoseconds()[1]*1e-9

    #------------------------------------------------------------
    #Functions related to data acquisition, prep
    #Read device dependent node information
    def read_device_depengency_nodes(self):
        package_name = 'controller'  # Replace with your ROS package name
        file_path = 'yaml/device_dependency.yaml'  # Path relative to the package root directory
        return  read_node_yaml_file(package_name, file_path)

    #Retrieve information about general-purpose computing nodes
    def read_non_device_depengency_nodes(self):
        package_name = 'controller'  # Replace with your ROS package name
        file_path = 'yaml/non_device_dependency.yaml'  # Path relative to the package root directory
        return read_node_yaml_file(package_name, file_path)
    
    #reading edge
    def read_comm_nodes(self):
        package_name='controller'
        file_path='yaml/topic.yaml'
        topic=read_topic_yaml_file(package_name, file_path)
        return topic
    
    #Update node list based on node number
    def update_nodes_list(self,nodes,node_num):
        nodes_list=[-1 for _ in range(len(nodes))]
        for index,num in enumerate(node_num):
            nodes_list[num]=nodes[index]
        return nodes_list
    
    #Update mapping based on node number
    def update_mapping_table(self,virs,node_num):
        vir_list=[[] for _ in range(len(node_num))]
        for index,num in enumerate(node_num):
            vir_list[num]=virs[index]
        return vir_list
    
    #Get the index of the general-purpose compute node
    def get_ndd_nodes_index(self):
        ndd_index=[]
        for index,node in enumerate(self.nodes):
            if node in self.ndd_nodes:
                ndd_index.append(index)
        return ndd_index

    #----------------------------------------------------
    #Data Acquisition Related Functions
    #Creating Subscribers and Callback Functions via Closures
    #Create a callback function based on the number of topics
    def create_ct_sub(self):
        sub=[]
        for i in range(len(self.topic)):
            def callback(i):
                def inner(msg):
                    #communication time
                    self.ct[self.topic[i][0]][self.topic[i][1]].append(msg.time)
 
                    #data size
                    self.cs[self.topic[i][0]][self.topic[i][1]].append(msg.size)
                    self.ct_size[self.topic[i][0]][self.topic[i][1]]=msg.size
                return inner
            subscription=self.create_subscription(MsgTrans,f'from_{str(self.topic[i][0])}_to_{str(self.topic[i][1])}',callback(i),10)
            sub.append(subscription)
        return sub

    #Get the execution matrix based on the execution time
    def create_et_sub(self):
        sub=[]
        for i in range(self.vir_V):
            def callback(i):
                def inner(msg):
                    self.et[i].append(msg.data)
                    # self.get_logger().info(f'et_{str(i)}:{str(msg.data)}')
                    # self.get_logger().info(f'et_{str(i)}_list:{str(self.et[i])}')
                return inner
            subscription=self.create_subscription(Float64,f'et{str(i)}',callback(i),10)
            sub.append(subscription)
        return sub

    #Update the value of the communication time matrix
    def update_ct(self,u,v):
        #u is the predecessor node and v is the successor node
        # index=self.topic.index([u,v])
        self.get_logger().info(f'{str(u)}:{str(self.vir_node_deployment_now[u])}      {str(v)}:{str(self.vir_node_deployment_now[v])}')
        # self.get_logger().info(f'from_{str(u)}_to_{str(v)} list:{str(self.ct[u][v])}')
        if self.vir_node_deployment_now[u]==self.vir_node_deployment_now[v] and len(self.ct[u][v])!=0:
            if self.ct_same[u][v]!=0:
                self.ct_same[u][v]=mean([mean(self.ct[u][v]),self.ct_same[u][v]])
            else:
                self.ct_same[u][v]=trim_and_average(self.ct[u][v])
            # self.get_logger().info(f"ct_same[{str(u)}][{str(v)}]={str(self.ct_same[u][v])}")
            self.ct[u][v]=[]
            self.cs[u][v]=[]
        #From the local to the edge
        elif self.vir_node_deployment_now[u]<self.vir_node_deployment_now[v] and len(self.ct[u][v])!=0:
            # self.get_logger().info(f'local to edge')
            if self.ct_ltoe[u][v]!=0:
                self.ct_ltoe[u][v]=mean([mean(self.ct[u][v]),self.ct_ltoe[u][v]])
            else:
                self.ct_ltoe[u][v]=trim_and_average(self.ct[u][v])
            # self.get_logger().info(f"ct_ltoe[{str(u)}][{str(v)}]={str(self.ct_ltoe[u][v])}")
            self.ct[u][v]=[]
        #From edge to local
        elif self.vir_node_deployment_now[u]>self.vir_node_deployment_now[v] and len(self.ct[u][v])!=0:
            # self.get_logger().info(f'edge to local')
            if self.ct_etol[u][v]!=0:
                self.ct_etol[u][v]=mean([mean(self.ct[u][v]),self.ct_etol[u][v]])
            else:
                self.ct_etol[u][v]=trim_and_average(self.ct[u][v])
            # self.get_logger().info(f"ct_etol[{str(u)}][{str(v)}]={str(self.ct_etol[u][v])}")
            self.ct[u][v]=[]
            
    #Providing data for linear programming
    def data_for_IR(self):
        for u,v in self.topic:
            if self.vir_node_deployment_now[u]<self.vir_node_deployment_now[v] and len(self.ct[u][v])!=0:
                self.time_lte.append(trim_and_average(self.ct[u][v]))
                self.size_lte.append(trim_and_average(self.cs[u][v]))
            elif self.vir_node_deployment_now[u]>self.vir_node_deployment_now[v] and len(self.ct[u][v])!=0:
                self.time_etl.append(trim_and_average(self.ct[u][v]))
                self.size_etl.append(trim_and_average(self.cs[u][v]))
        

    #Matrix for updating execution time
    def update_et(self,node_num):
        if len(self.et[node_num])!=0 and sum(self.et[node_num])>0:
            # self.get_logger().info(f'node_num{str(node_num)}:{str(self.et[node_num])}')
            if self.vir_node_deployment_now[node_num]==0 :
                self.et_edge[node_num]=statistics.mean(self.et[node_num])
                # if self.et_local[node_num]==0:
                #     self.et_local[node_num]=mean(self.et[node_num])
                # else:
                #     self.et_local[node_num]=mean([self.et_local[node_num],mean(self.et[node_num])])

            elif self.vir_node_deployment_now[node_num]==1 :
                self.et_edge[node_num]=statistics.mean(self.et[node_num])
                # if self.et_edge[node_num]==0:
                #     self.et_edge[node_num]=statistics.mean(self.et[node_num])
                # else:
                #     self.et_edge[node_num]=mean([self.et_edge[node_num],statistics.mean(self.et[node_num])])
                # self.v_et[node_num][1]=statistics.mean(self.et[node_num])
            self.et[node_num]=[]
                # self.get_logger().info(f'vir_node{str(node_num)} {str(self.v_et[node_num])}')


    def update_v_et(self):
        for i in range(self.vir_V):
            # self.get_logger().info(f"i={str(i)}")
            self.v_et[i][0]=self.et_local[i]
            self.v_et[i][1]=self.et_edge[i]

    #Calculation of preemptive tasks based on a matrix of communications with equipment
    def get_predecessors_and_successors(self):
        predecessors=[[] for _ in range(self.vir_V)]
        successors=[[] for _ in range(self.vir_V)]
        for i,j in self.topic:
            predecessors[j].append(i)
            successors[i].append(j)
        return predecessors,successors
    
    #------------------------------------------------------
    #Procedures related to process initiation

    #The way to run a node
    def node_command(self,package,node_name,state):
        command = ['ros2','run',str(package),str(node_name),str(state)]
        os.execvp(command[0],command)
    
    #Creating a node process
    def create_node_process(self,package_name,node_name,state):
        node_index=self.nodes.index(node_name)
        if node_name in self.dd_nodes:
            index=self.dd_nodes.index(node_name)
            self.dd_process[index]=Process(target=self.node_command,args=(package_name,node_name,state))
        elif node_name in self.ndd_nodes:
            index=self.ndd_nodes.index(node_name)
            self.ndd_process[index]=Process(target=self.node_command,args=(package_name,node_name,state))
            self.ndd_deployment[index]=0
            
        self.is_executed[node_index]=0
        self.get_logger().info(f'load node: {package_name}.{node_name}')


    #Running node processes
    def run_node_process(self,node_name):
        node_index=self.nodes.index(node_name)
        self.process[node_index].start()

    #Close the current process
    def destroy_node_process(self,node_name):
        self.get_logger().info(f"node name:{node_name}")
        node_index=self.nodes.index(node_name)
        if self.is_executed[node_index]==0:
            if node_name in self.dd_nodes:
                index=self.dd_nodes.index(node_name)
                if self.dd_process[index]!=None:
                    parent = psutil.Process(self.dd_process[index].pid)
                    for child in parent.children(recursive=True):
                        child.terminate()
                    parent.terminate()
                    del self.dd_process[index]
                    self.dd_process.insert(index,None)
                else:
                    self.get_logger().info(f'node {node_name} is not executed')
            elif node_name in self.ndd_nodes:
                index=self.ndd_nodes.index(node_name)
                if self.ndd_process[index]!=None:
                    parent = psutil.Process(self.ndd_process[index].pid)
                    for child in parent.children(recursive=True):
                        child.terminate()
                    parent.terminate()
                    del self.ndd_process[index]
                    self.ndd_process.insert(index,None)
                    self.ndd_deployment[index]=-1
                    self.get_logger().info(f'{node_name} destroy in local')
                else:
                    self.get_logger().info(f'node {node_name} is not executed')
            self.is_executed[node_index]=-1
        elif self.is_executed[node_index]==1: 
            self.send_node_control_request(self.packages[node_index],node_name,False)
        else:
            self.get_logger().info(f'node {node_name} is not executed')

    #Destroy all nodes
    def destroy_all_node(self):
        for index,node_name in enumerate(self.nodes):
            if self.is_executed[index]==0:
                self.destroy_node_process(node_name)
            elif self.is_executed[index]==1:
                self.send_node_control_request(self.packages[index],node_name,False)
                self.get_logger().info(f'node {node_name} destroyed')
            else:
                self.get_logger().info(f'node {node_name} is not executed')


    #-------------------------------------------------------
    #Programs related to double-ended communication
    
    #Send node to edge to control startup or shutdown.
    #The parameter state here is whether the node starts or ends the task
    def send_node_control_request(self,package_name,node_name,on_or_off):
        while not self.node_control_client.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                self.get_logger().error('Interruped while waiting for the server.')
                return
            else:
                self.get_logger().info('node_control_client node not available, waiting again...')
        request = NodeControl.Request()
        request.package=package_name
        request.node=node_name
        request.state=on_or_off
        future = self.node_control_client.call_async(request)  

        rclpy.spin_until_future_complete(self,future)
        response=future.result()
        #After booting the node at the edge, modify the flag bit
        index=self.nodes.index(node_name)
        ndd_index=self.ndd_nodes.index(node_name)
        if response.result==True:
            self.get_logger().info(f'{node_name} executing in edge')
            self.is_executed[index]=1
            self.ndd_deployment[ndd_index]=1
            self.get_logger().info(f'node executed:{str(self.is_executed)}')
        else:
            self.get_logger().info(f'{node_name} destroy in edge')
            self.is_executed[index]=-1
            self.ndd_deployment[ndd_index]=-1
            self.get_logger().info(f'node executed:{str(self.is_executed)}')

    #Linear Programming Data Acquisition
    def send_data_request(self,num):
        while not self.LRdata_client.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                self.get_logger().error('Interruped while waiting for the server.')
                return
            else:
                self.get_logger().info('LRdata_client node not available, waiting again...')
        request = LRdata.Request()
        request.data='n'*1024*num
        request.time=self.current_time()

        future = self.LRdata_client.call_async(request)  

        rclpy.spin_until_future_complete(self,future)
        response=future.result()
        downtime=self.current_time()-response.time
        self.size_lte.append(len(message_to_csv(request)))
        self.size_etl.append(len(message_to_csv(response)))
        self.time_lte.append(response.uptime)
        self.time_etl.append(downtime)


    #-------------------------------------------------------------------
    #Node Deployment Related Operations
    #Actual node deployments based on general-purpose computing deployments
    def get_act_node_deployment(self,non_device_node_deployment):
        act_node_deployment=[0 for _ in range(self.act_V)]
        for i,j in zip(self.ndd_index,non_device_node_deployment):
            act_node_deployment[i]=j
        return act_node_deployment
    
    #Calculate the deployment of virtual nodes from the deployment of actual nodes
    def act_node_mapping_vir_node_deployment(self):
        vir_node_deployment=[ -1 for _ in range(self.vir_V)]
        for index,list in enumerate(self.mapping):
            for num in list:
                vir_node_deployment[num]=self.is_executed[index]
        return vir_node_deployment
    
    #Getting virtual node deployment tables for non-device dependent nodes via general purpose compute nodes
    def mapping_vir_node_deployment(self,non_device_node_deployment):
        deployment=[0 for _ in range(self.vir_V)]
        for i in range(len(self.mapping)):
            if i in self.ndd_index:
                for j in self.mapping[i]:
                    deployment[j]=non_device_node_deployment[self.ndd_index.index(i)]
        return deployment

    
    #----------------------------------------------
    #DAG related programs
    #Create the current adjacency matrix based on the deployment results
    def Create_the_adjacency_matrix(self,now_vir_node_deployment,ct_same,ct_ltoe,ct_etol):
        # print("now_vir_node_deployment:",now_vir_node_deployment)
        new_adj_matrix=[[0 for _ in range(self.vir_V)] for _ in range(self.vir_V)]
        for i in range(self.vir_V):
            for j in self.predecessors[i]:
                if now_vir_node_deployment[i]==now_vir_node_deployment[j]:
                    new_adj_matrix[j][i]=ct_same[j][i]
                elif now_vir_node_deployment[i]<now_vir_node_deployment[j] :
                    new_adj_matrix[j][i]=ct_ltoe[j][i]
                elif now_vir_node_deployment[i]>now_vir_node_deployment[j] :
                    new_adj_matrix[j][i]=ct_etol[j][i]
            for k in self.successors[i]:
                if now_vir_node_deployment[k]==now_vir_node_deployment[i]:
                    new_adj_matrix[i][k] = ct_same[i][k]
                elif now_vir_node_deployment[k]>now_vir_node_deployment[i]:
                    new_adj_matrix[i][k] = ct_ltoe[i][k]
                elif now_vir_node_deployment[k]<now_vir_node_deployment[i]:
                    new_adj_matrix[i][k] = ct_etol[i][k]
        #Return the new adjacency matrix
        return new_adj_matrix

    #topological sorting
    def topological_sort(self,adj_matrix):
        indegree = [0] * self.vir_V
        for i in range(self.vir_V):
            for j in range(self.vir_V):
                if adj_matrix[i][j] != 0:
                    indegree[j] += 1
        stack = [i for i in range(self.vir_V) if indegree[i] == 0]
        topo_order = []
        while stack:
            u = stack.pop()
            topo_order.append(u)
            for v in range(self.vir_V):
                if adj_matrix[u][v] != 0:
                    indegree[v] -= 1
                    if indegree[v] == 0:
                        stack.append(v)

        return topo_order

    #Calculate the critical path from the adjacency matrix
    def find_critical_path(self,adj_matrix,now_vir_node_deployment):
        topo_order = self.topological_sort(adj_matrix)
        dist = [float('-inf')] * self.vir_V
        dist[0] = 0
        prev = [None] * self.vir_V
        for u in topo_order:
            if dist[u] != float('-inf'):
                for v in range(self.vir_V):
                    if adj_matrix[u][v] != 0:
                        if dist[v] < dist[u] + adj_matrix[u][v]+self.v_et[v][now_vir_node_deployment[v]]:
                            dist[v] = dist[u] + adj_matrix[u][v]+self.v_et[v][now_vir_node_deployment[v]]
                            prev[v] = u
        path = []
        current = self.vir_V-1
        while current is not None:
            path.append(current)
            current = prev[current]
        path.reverse()
        print(dist)
        return path

    #Calculate the total time of the critical path
    def get_critical_path_time(self, critical_path):
        #总执行时间
        execution_time = comm_time = 0.0
        num = 0
        for i in critical_path:
            execution_time += self.v_et[i][self.vir_node_deployment[i]]
            if num<len(critical_path)-1:
                if self.vir_node_deployment[i] == self.vir_node_deployment[i+1]:
                    comm_time += self.ct_same[i][i+1]
                elif self.vir_node_deployment[i] > self.vir_node_deployment[i+1]:
                    comm_time += self.ct_etol[i][i+1]
                
                num += 1
        return execution_time+comm_time
    
    #----------------------------------------------------------------------------
    #binary integer programming algorithm
    #Encapsulating binary integer planning algorithms
    #Output the deployment of new non-device dependent nodes
    def binary_integer_programming(self,critical_path,ct_ltoe,ct_etol):
        #Integer nonlinear programming to obtain new general-purpose computing node deployments
        #Defining the problem
        non_d_n_deployment=[]
        prob = pulp.LpProblem("0-1_Knapsack_Problem", pulp.LpMinimize)

        # Define variables, define as many variables related to the general purpose computing nodes as there are general purpose computing nodes.
        variables = [pulp.LpVariable(f'x_{i}', cat='Binary') for i in range(len(self.ndd_nodes))]
        #Get the virtual node deployment for calculating execution time
        vir_node_deployment = self.mapping_vir_node_deployment(variables)
        print("vir_node_deployment:", vir_node_deployment)
        #Actual node deployment for constraints
        act_node_deployment = self.get_act_node_deployment(variables)
        print("act_node_deployment:", act_node_deployment)

        #Adding a dissimilarity constraint
        xor_result = [pulp.LpVariable(f'xor_result{i}', cat='Binary') for i in range(len(critical_path) - 1)]

        #Creating Cross-Device Communication Time Constraints
        tau_result = [pulp.LpVariable(f"tau_{i}", lowBound=0) for i in range(len(critical_path) - 1)]  # z_i 表示 y_i * [x_i * τ_ite + x_{i+1} * τ_ett]

        print("xor_result:", xor_result)
        for i in range(len(critical_path) - 1):
            add_xor_constraint(prob, vir_node_deployment[i], vir_node_deployment[i + 1], xor_result[i])
            add_tau_constraint(prob, vir_node_deployment[i], ct_etol[i][i+1], vir_node_deployment[i+1], ct_ltoe[i][i+1],xor_result[i],tau_result)



        #objective function
        prob += objective_function(vir_node_deployment, xor_result, critical_path, self.v_et, self.ct_same,tau_result), "Total Value"

        #Adding constraints
        prob += pulp.lpSum([self.process_cpu_usage[i] * (1 - act_node_deployment[i]) for i in range(len(self.process_cpu_usage))]) <= self.idle_cpu, "CPU_constraint"
        prob += pulp.lpSum([self.process_mem_usage[i] * (1 - act_node_deployment[i]) for i in range(len(self.process_mem_usage))]) <= self.idle_mem, "MEM_constraint"
     
        #Calling the solver
        prob.solve()

        #output result
        for index, variable in enumerate(prob.variables()):
            if variable.name.startswith('x_'):  #Only output variables that begin with 'x_'
                print(f"{variable.name} = {variable.varValue}")
                non_d_n_deployment.append(int(variable.varValue))

        print("Total Value =", pulp.value(prob.objective))

        print("result:", non_d_n_deployment)
        return non_d_n_deployment
    
    #Timer callback function for updating the policy
    def tmr_cb(self):
        self.data_for_IR()
        #Dual-end communication data to obtain data for linear programming
        #It was intended to rely only on communication data between nodes for collection, but there are problems
        #The amount of data to be communicated is too small, 
        #and there are large fluctuations in the data during transmission, 
        #which makes it difficult to calculate when performing linear programming.
        for i in range(1,6):
            self.send_data_request(3000*i)
        
        #linear programming
        m_lte,b_lte=calculate_slope_intercept(self.size_lte,self.time_lte)
        m_etl,b_etl=calculate_slope_intercept(self.size_etl,self.time_etl)
        pre_time_lte=[[ 0 for _ in range(self.vir_V)] for _ in range(self.vir_V)]
        pre_time_etl=[[ 0 for _ in range(self.vir_V)] for _ in range(self.vir_V)]
        for u,v in self.topic:
            pre_time_lte[u][v]=predict_y(m_lte,b_lte,self.ct_size[u][v])
            pre_time_etl[u][v]=predict_y(m_etl,b_etl,self.ct_size[u][v])
        #Updating of execution time data
        for i in range(self.vir_V):
            self.update_et(i)
        self.update_v_et()
        #Construction of an adjacency matrix based on communication time
        now_vir_node_deployment=self.act_node_mapping_vir_node_deployment()
        matrix=self.Create_the_adjacency_matrix(now_vir_node_deployment,self.ct_same,pre_time_lte,pre_time_etl)
        critical_path=self.find_critical_path(matrix,now_vir_node_deployment)
        #Access to node deployment scenarios
        non_node_deployment_new=self.binary_integer_programming(critical_path,pre_time_lte,pre_time_etl)
        #找到节点部署之间的不同
        change_index=find_different_indices(non_node_deployment_new,self.ndd_deployment)
        #每次只卸载一个节点到边缘端，但是从边缘端节迁移到本地端的点都要
        flag=0
        for i in change_index:
            if self.ndd_deployment[i]==0 and  flag==0:
                self.destroy_node_process(self.ndd_nodes[i])
                self.send_node_control_request(self.ndd_packages[i],self.ndd_nodes[i],True)
                flag=1
            else:
                self.send_node_control_request(self.ndd_packages[i],self.ndd_nodes[i],False)
                self.create_node_process(self.ndd_packages[i],self.ndd_nodes[i],True)
                self.ndd_process[i].start()
        #Empty data
        self.size_lte=[]
        self.size_etl=[]
        self.time_lte=[]
        self.time_etl=[]

    

def main(args=None):
    rclpy.init(args=args) #Initialize rclpy
    local =Master_local("local")

    data_acquisition=True
    #------------------------------------------------
    #Step 0: Create device dependent nodes
    for index in range(len(local.dd_nodes)):
    # for index in range(1):
        package_name=local.dd_packages[index]
        node_name=local.dd_nodes[index]
        local.create_node_process(package_name,node_name,True)
        # local.load_and_start_node(package_name,file_name,class_name,node_name,True)
    #Device dependent node startup
    for process in local.dd_process:
        if process!=None:
            process.start() 
            # local.get_logger().info(f"pid={process.pid}")
    time.sleep(5)
    #------------------------------------------------
    #Step 1：Data collection
    #Starting Device Dependency Nodes
    #收集基础数据，为第一轮决策做准备
    #Capture remaining CPU utilization
    idle_cpu=[]
    idle_mm=[]
    for i in range(10):
        idle_percent=get_idle_cpu_usage()
        idle_mem=get_idle_mem_usage()
        idle_cpu.append(idle_percent)
        idle_mm.append(idle_mem)
        # local.get_logger().info(f"Idle CPU Usage: {idle_percent}%")
    local.idle_cpu=trim_and_average(idle_cpu)
    local.get_logger().info(f"idle_cpu={str(local.idle_cpu)}")
    time.sleep(5)
    local.idle_mem=trim_and_average(idle_mm)
    # local.get_logger().info(f"Idle CPU Usage: {local.idle_cpu}%")
    #Save spare utilization locally
    with open(f'data/idle_cpu.txt','w') as file:
        file.write(f'{str(local.idle_cpu)}')
        file.write('\n')
    with open(f'data/idle_mem.txt','w') as file:
        file.write(f'{str(local.idle_mem)}')
        file.write('\n')

    #This part of the program is used for data acquisition
    if data_acquisition==False:
        #Rotate the execution of general-purpose computation nodes on the local side
        for choice_index in range(0,len(local.ndd_nodes)):
            #Place the node with the current index on the local side and execute it.
            for index,node_name in enumerate(local.ndd_nodes):
                #Deploy locally
                if index==choice_index:
                    #Create the corresponding node process
                    local.create_node_process(local.ndd_packages[index],local.ndd_nodes[index],True)
                    # local.get_logger().info(f"pid={local.ndd_process[index].pid}")
                    # time.sleep(10)
                    
                #Other nodes are deployed at the edge
                else:
                    local.send_node_control_request(local.ndd_packages[index],local.ndd_nodes[index],True)
            
            #Update the current virtual node deployment policy
            local.vir_node_deployment_now=local.act_node_mapping_vir_node_deployment()
            local.get_logger().info(f"vir_node_deployment_now:{local.vir_node_deployment_now}")

            #Start the selected general purpose compute node
            local.ndd_process[choice_index].start()
            time.sleep(15)#Wait for all nodes to finish booting
            #采集数据
            cpu_usage=[]
            mem_usage=[]
            tm=0
            while rclpy.ok() and tm<30:
                rclpy.spin_once(local,timeout_sec=1)
                #Get the current idle CPU utilization
                cpu_now=get_idle_cpu_usage()
                local.get_logger().info(f"cpu_now={str(cpu_now)}")
                mem_now=get_idle_mem_usage()
                # local.get_logger().info(f"IDLE CPU Usage: {idle_now}%")
                cpu_usage.append(cpu_now)
                mem_usage.append(mem_now)
                tm+=1
            node_index=local.nodes.index(local.ndd_nodes[choice_index])
            #Current idle CPU utilization-Previously idle CPU utilization=
            local.process_cpu_usage[node_index]=local.idle_cpu-trim_and_average(cpu_usage)
            local.process_mem_usage[node_index]=local.idle_mem-trim_and_average(mem_usage)
            # local.get_logger().info(f"{local.ndd_nodes[choice_index]} CPU Usage: {local.idle_cpu-mean(cpu_usage)}%")
            #Record the current CPU utilization of the general-purpose computing nodes
            with open(f'data/cpu_usage.txt','a') as file:
                local.get_logger().info(f"{node_index},{local.process_cpu_usage[-1]}")
                line=f"{choice_index},{local.process_cpu_usage[-1]}"
                file.write(line + '\n')

            with open(f'data/mem_usage.txt','a') as file:
                local.get_logger().info(f"{node_index},{local.process_mem_usage[-1]}")
                line=f"{choice_index},{local.process_mem_usage[-1]}"
                file.write(line + '\n')
            local.get_logger().info(f"process_mem_usage:{str(local.process_mem_usage)}")

            #Destruction of general purpose computing nodes
            for node_name in local.ndd_nodes:
                local.destroy_node_process(node_name)
            del tm
            #Update communication time
            for u,v in local.topic:
                local.update_ct(u,v)
            with open("data/ct_ltoe.txt", "w") as f:
                json.dump(local.ct_ltoe, f)
            with open("data/ct_same.txt", "w") as f:
                json.dump(local.ct_same, f)
            with open("data/ct_etol.txt", "w") as f:
                json.dump(local.ct_etol, f)

            #Update execution time
            for i in range(local.vir_V):
                local.update_et(i)
            with open("data/et_local.txt", "w") as f:
                json.dump(local.et_local, f)
            with open("data/et_edge.txt", "w") as f:
                json.dump(local.et_edge, f)
            
            local.get_logger().info('data getting complete once!!!!!!!!!!!!!!!!')
            time.sleep(10)

        local.get_logger().info(f"All completed !!!!!!!!!!!!")


    
    else:
        #data reading
        local.process_cpu_usage=read_data_to_list('data/cpu_usage.txt')
        local.process_mem_usage=read_data_to_list('data/mem_usage.txt')
        local.et_local=read_list_from_file('data/et_local.txt')
        local.et_edge=read_list_from_file('data/et_edge.txt')

        local.ct_etol=read_list_from_file('data/ct_etol.txt')
        local.ct_ltoe=read_list_from_file('data/ct_ltoe.txt')
        local.ct_same=read_list_from_file('data/ct_same.txt')

    #------------------------------------------
    local.update_v_et()
    #Initialization, assuming the current nodes are all deployed locally
    vir_node_deployment_init=[0 for _ in range(local.vir_V)]
    #Obtain the communication adjacency matrix for the current situation based on the current node deployments
    matrix=local.Create_the_adjacency_matrix(vir_node_deployment_init,local.ct_same,local.ct_ltoe,local.ct_etol)
    #Finding the DAG critical path based on the adjacency matrix
    critical_path=local.find_critical_path(matrix,vir_node_deployment_init)
    #这里记录的应该是当前的节点部署决策，如果两个节点部署决策不同，则进一步执行接下来的
    # local.lcp=critical_path
    #Calculate the execution time of the DAG
    DAG_etime=local.get_critical_path_time(critical_path)
    print("execution time of the DAG: ", DAG_etime)
    
    #Computing Deployment Strategies
    non_node_deployment_new=local.binary_integer_programming(critical_path,local.ct_ltoe,local.ct_etol)
    #Deploy general-purpose compute nodes according to policy
    for index,i in enumerate(non_node_deployment_new):
        if i==0:
            local.create_node_process(local.ndd_packages[index],local.ndd_nodes[index],True)
            local.ndd_process[index].strat()
        else:
            local.send_node_control_request(local.ndd_packages[index],local.ndd_nodes[index],True)

    local.get_logger().info("Node Initialization Deployment Completed")
    #Create timers for updating node deployment policies
    local.tmr=local.create_timer(int(DAG_etime*0.75),local.tmr_cb)

    while rclpy.ok():
        rclpy.spin_once(local)
        
    