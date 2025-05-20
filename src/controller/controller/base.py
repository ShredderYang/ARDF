import psutil
import os
import yaml
import psutil
import time
from threading import Thread
from queue import Queue

usage=[]



#Read yaml file with node information
def read_node_yaml_file(package_name, file_path):
    # Constructing full file paths
    full_path = 'src/'+package_name + '/' + file_path
    name=[]
    classes=[]
    packages=[]
    files=[]
    nodes_num=[]
    func_num=[]
    # Reading a YAML file
    if os.path.exists(full_path):
        with open(full_path, 'r', encoding='utf-8') as file:
            data = yaml.safe_load(file)
            for node in data['nodes']:
                name.append(node.get('name'))
                classes.append(node.get('class'))
                files.append(node.get('file'))
                
                packages.append(node.get('package'))
                nodes_num.append(node.get('num'))
                func_num.append(node['vir'])
        return name,classes,files,packages,nodes_num,func_num
    else:
        return [],[],[],[],[],[]
    
def read_topic_yaml_file(package_name, file_path):
    full_path = 'src/'+package_name + '/' + file_path
    publisher=[]
    if os.path.exists(full_path):
        with open(full_path, 'r', encoding='utf-8') as file:
            data = yaml.safe_load(file)
            for  topic in data['topic']:
                publisher.append(topic['edge'])
        return publisher
    else:
        return []
    
def read_topic_yaml_file(package_name, file_path):
    full_path = 'src/'+package_name + '/' + file_path
    publisher=[]
    if os.path.exists(full_path):
        with open(full_path, 'r', encoding='utf-8') as file:
            data = yaml.safe_load(file)
            for  topic in data['topic']:
                publisher.append(topic['edge'])
        return publisher
    else:
        return []
    
def load_data_to_2d_list(file_path):
    data = []
    with open(file_path, 'r') as file:
        lines = file.readlines()
        for i, line in enumerate(lines):
            if i!= len(lines)-1:
                row = line.strip().split(',')
                num=[float(i) for i in row]
                data.append(num)
    return data

def find_different_indices(list1, list2):
    #Check if the list lengths are equal
    if len(list1) != len(list2):
        raise ValueError("两个列表长度必须一致")

    # Record the indexes of the different elements
    different_indices = []

    #Iterate through each index and compare elements
    for index, (elem1, elem2) in enumerate(zip(list1, list2)):
        if elem1 != elem2:
            different_indices.append(index)

    return different_indices