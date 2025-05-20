#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import yaml
import os
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from controller_api.msg import StringList
from controller_api.srv import NodeControl,LRdata
from std_msgs.msg import String
import asyncio
from lifecycle_msgs.srv import GetState
from multiprocessing import Process,set_start_method
import signal
import sys
import psutil
sys.path.append('src/controller/controller')

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,  
            reliability=ReliabilityPolicy.RELIABLE  
        )



class Master_edge(Node):
    def __init__(self, name):
        super().__init__(name)          
        #Subscribe to the node information, get the node name and package name that needs to be executed
        self.node_control_service=self.create_service(NodeControl,'node_control',self.node_control_cb)
        self.LRdata_service=self.create_service(LRdata,'LR_data',self.LRdata_cb)
        #Used to record the name of the node that is already executing
        self.node_record=[]
        #Create an actuator list for logging actuators
        self.process=[] 
        self.get_logger().info("Node Edge init completed")  

    def current_time(self):
        time=self.get_clock().now()
        return time.seconds_nanoseconds()[0]+time.seconds_nanoseconds()[1]*1e-9


    def node_control_cb(self,request,response):
        #Determine if the current node is already executing at the edge
        if request.state==True and request.node not in self.node_record:
            #Startup node
            self.create_node_process(request.package,request.node)
            self.get_logger().info(f'node {request.node} is executing')
            response.result=True
        elif request.state==False and request.node in self.node_record:
            #Shutdown node
            self.destroy_node_process(request.node)
            self.get_logger().info(f'node {request.node} is detoryed')
            response.result=False
        return response

    def LRdata_cb(self,request,response):
        self.get_logger().info("LRdata service get")
        response.uptime=self.current_time()-request.time
        response.data=request.data
        response.time=self.current_time()
        return response


    def node_command(self,package,node_name):
        command = ['ros2','run',str(package),str(node_name),'True']
        os.execvp(command[0],command)

    def create_node_process(self,package_name,node_name):
        self.node_record.append(node_name)
        process=Process(target=self.node_command,args=(package_name,node_name))
        self.process.append(process)
        self.get_logger().info(f'load node: {package_name}.{node_name}')
        process.start()
        self.get_logger().info(f'run node {node_name}')


    #Delete actuators from the list
    def delete_process(self,i):
        parent = psutil.Process(self.process[i].pid)
        for child in parent.children(recursive=True):
            child.terminate()
        parent.terminate()
        del self.process[i]
        


    #Stop and destroy nodes
    def destroy_node_process(self,node_name):
        node_index=self.node_record.index(node_name)
        if self.node_record[node_index]!=None:
            self.delete_process(node_index)
            del self.node_record[node_index]
            self.get_logger().info(f"destroy node {node_name}")
        else:
            self.get_logger().info(f"node {node_name} is not executed")

async def Node_main(args=None):

    rclpy.init(args=args)

    edge = Master_edge(f"master_edge")
    try:
        while rclpy.ok():
            rclpy.spin_once(edge,timeout_sec=1)
    except KeyboardInterrupt:
        for index,process in enumerate(edge.process):
            edge.delete_process(index)
        rclpy.shutdown() 



def main(args=None):
    asyncio.run(Node_main())