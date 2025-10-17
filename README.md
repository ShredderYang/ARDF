# ARDF：An Adaptive ROS2 Node Deployment Framework in Mobile Edge-Robot Systems
This project has developed an adaptive node deployment system designed for Mobile Edge Computing (MEC) environments, aiming to optimize the allocation of computing tasks between robots and edge servers. Through relatively simple modeling and algorithm design, it dynamically adjusts the deployment strategy of ROS2 nodes between robots and edge servers, significantly reducing the response time of computationally intensive tasks.

## 1.Start
This program was developed, executed, and tested on an Ubuntu 20.04 machine with ROS2-Foxy.  
1.Ubuntu 20.04 Installation Package：https://releases.ubuntu.com/20.04.6/?_ga=2.149898549.2084151835.1707729318-1126754318.1683186906  
2.ROS2 Foxy Installation：https://docs.ros.org/en/foxy/Installation/Ubuntu-Install-Debians.html  
3.Required Python packages (as far as I can recall, these are the only ones; additional packages will be supplemented later if any are identified)：
```
yaml
asyncio
multiprocessing
signal
psutil
itertools
pulp
numpy
statistics
json
subprocess
```

## 2.Idea
### 1.Node Classification
Nodes are categorized into two types based on their hardware dependency and deployment flexibility:
* device-dependent nodes
  * Dependency: Rely on specific hardware devices, such as cameras and LiDAR.
  * Deployment Restriction: Cannot be offloaded to other devices; must run on the local device
* general-purpose computational nodes
  * Computation Requirement: Only need to receive information to perform calculations.
  * Deployment Flexibility: Can either run on the local device or be migrated to edge servers for computation.

A variable \( x_i \) is created to indicate the deployment location of node \( i \) , with the following value rules:
* For **device-dependent nodes**: Can only be deployed on the local device, so set \( x_i = 0 \).
* For **general-purpose computational nodes**:  Support deployment on both local devices and edge devices, so \( x_i \in \{0, 1\} \).
  * \( x_i = 0 \): The node is deployed on the local device.
  * \( x_i = 1 \): The node is deployed on the edge server.
    
The configuration parameters of the two node types (including hardware dependency attributes and deployment rules) are separately written into a YAML configuration file for unified management and calling.
***YAML file format***
* **name**: Represents the node name.
* **class**: Represents the node class
* **package**: Represents the package name where the node is located.
* **num**: Represents the node number.
* **vir**: Represents the virtual node number mapped by the current node.
The information required to run a node includes the package name and node name. Other information is collected and retained because the node running method in previous versions was different, and it has not been removed yet.  
<img width="236" height="140" alt="image" src="https://github.com/user-attachments/assets/6ffeab99-220c-4dc5-bb3f-dcb415a90cde" />  

### 2.Model the ROS Application as A DAG Model
Each ROS node may execute different functions corresponding to multiple distinct tasks. We consider that such a ROS node encompasses multiple different functional modules. Herein, we abstract each function of the ROS node into a virtual node, which serves as a basic node constituting the Directed Acyclic Graph (DAG). During the execution process, the execution time of each virtual node is collected independently.
To put it simply, each executable component within the original node is treated as an individual (virtual) node, and data collection is performed for each separately.    
The Node configuration of the ROS application is written into three YAML files, which are respectively:
- Node configuration for the device-dependent node set
- Node configuration for the general computing node set
- Definition of communication edges between various virtual nodes
  
***Communication Edges YAML File Content***
For each directed edge, the numerical values contained therein represent the IDs of virtual nodes — the first value corresponds to the sending node, and the second to the receiving node. The directed acyclic graph (DAG) can be constructed directly based on these directed edges.  
> [!NOTE]
> "Virtual node ID" refers to the unique identifier of the virtual node abstracted from the original ROS node, which is consistent with the "vir" parameter defined in the earlier node configuration.

<img width="150" height="116" alt="image" src="https://github.com/user-attachments/assets/cd770608-a89f-4c75-a3d6-6bd2612b7f42" />  

Thus, the collected basic data and information can be used as the basic data of nodes. An adjacency matrix is constructed based on the relationships between edges, and the critical path is obtained through topological sorting.  

### 3.Establish the Shortest Path Model and Solve It
After obtaining the critical path, each general computing node has two deployment decisions: deployment on the local end or deployment on the edge end. A decision variable \( x_i \) is defined and then mapped to the virtual nodes on the critical path. This decision variable, together with the decision variables of device-dependent nodes on the critical path (fixed at 0), forms a list. A shortest path model is established based on the collected data from both ends.  
<img width="1207" height="360" alt="image" src="https://github.com/user-attachments/assets/2485ffc4-b7c8-44d5-a508-8cf82222b60d" />  
The problem is solved through binary linear programming, and the PuLP library is employed herein to construct a minimization problem. The objective function obtained from the calculation serves as the formula for calculating the execution time of the critical path.  

Then, add constraints on computing resources, restricting CPU utilization and memory. Set an upper limit for utilization to prevent performance degradation caused by unforeseen computing demands.

### 4.Inter-device Communication Time Prediction
Due to the tight deadline for submission, a simple method was adopted to estimate the inter-device communication time. A separate linear regression experiment was conducted, which showed a linear relationship between communication time and the size of communication data under the condition of constant bandwidth. Therefore, this linear relationship was directly used for estimation. 

Initially, we intended to directly use the communication data between nodes to estimate the overall communication time. However, we found that the collected communication time data was unstable. Therefore, we separately wrote a timer function to collect the communication data between the two parties at regular intervals. Based on the time data collected within the timer, we calculated the slope and intercept of the linear regression, and then used them to infer all communication times. This method is functional but still not very accurate.

## 3.Platform Construction
### 1.Platform
Actually, it's just two nodes driving the other nodes. First, you need to set up a ROS2 workspace, then place the two packages—`controller` and `controller_api`—into the `src` directory. Within the `controller` package, `master_local` represents the node running on the local machine, and `master_edge` represents the node running on the edge device. These two nodes are the main ones, and each is responsible for controlling the execution and termination of other nodes.  
For launching controlled nodes, I ultimately chose to use the `execvp` function from Python's `os` module to spawn node processes. (I recently realized that `os.execvp` replaces the current process with a new one—but somehow it works fine for me... the main process doesn't seem to get replaced, and logs from all these nodes are outputting normally...)

<img width="738" height="360" alt="image" src="https://github.com/user-attachments/assets/fdc54210-399b-4d96-a95a-12787b6ddeef" />  

These two nodes communicate with each other using both topics and services. After the local node finishes reading three YAML files, it sends information about the nodes that need to run on the edge side to the edge node, so the edge node knows which nodes it should manage and launch.
The local node collects execution times and communication times via topic subscriptions. Specifically, a closure was designed to dynamically create corresponding subscribers and callback functions based on the EDGE information read from the YAML files. Execution times are collected in a similar manner.

### 2.Pre-data Collection
For device-dependent nodes, there is no need for deployment on remote devices—they only need to run locally. Therefore, before data collection begins, these device-dependent nodes are launched on the local machine first. During this period, the remaining CPU utilization and memory usage are collected and saved into a TXT file. (Idle CPU utilization and idle memory data must be collected every time.)

Then, data from general-purpose computing nodes is collected: the nodes in the set are deployed one by one on the local device, while the remaining nodes are deployed on the edge device. During this process, the execution time of the current node on the local side and all communication times are recorded.  This approach also captures inter-device communication times between all node pairs. These collected data serve as baseline metrics to inform the initial node deployment decision.

Both execution and communication data at runtime are obtained via topic-based communication. At regular intervals, each node sends the accumulated communication times and execution times to the local controller node, as illustrated below. Typically, the timer interval for this reporting is determined based on the publishing frequency of the topic sent from virtual node 0 to virtual node 3—usually set as a multiple of that time interval.  
This approach is designed to prevent multiple nodes from repeatedly sending data to the local controller node simultaneously, which could otherwise congest the communication channel.

<img width="606" height="64" alt="image" src="https://github.com/user-attachments/assets/95472db2-0e5a-41a5-9f04-e05c06609830" />  

<img width="290" height="102" alt="image" src="https://github.com/user-attachments/assets/5cf8cf35-435a-4bc4-a326-44434992706a" />  

<img width="706" height="58" alt="image" src="https://github.com/user-attachments/assets/03a2d69d-18b7-48e0-aa8b-fa0794b00a3f" />  

<img width="660" height="282" alt="image" src="https://github.com/user-attachments/assets/897a3533-3589-4f2f-89af-67b11146fb76" />  

### 3.Node Deployment 
The deployment decisions for all general-purpose computing nodes can be obtained using a binary integer programming (BIP) approach. By comparing the newly computed optimal deployment decision with the current node deployment configuration, the node with the smallest ID that differs between the two configurations is identified for offloading.  
Only one node is offloaded to the edge device at a time. After offloading, data is re-collected, and a new deployment decision is made. When a node is offloaded to the edge, communication between the local and edge devices consumes bandwidth, which may alter communication times. Therefore, it is necessary to re-collect runtime data and re-run the decision-making process to adapt to the updated system conditions.

## Additional Notes
This is my first time writing a README on GitHub—please forgive any shortcomings. If anything is unclear, feel free to leave a comment, and I’ll address it promptly.

I'm currently under a lot of pressure from graduation deadlines and quite busy, so I might not have time to organize the demo in the near future. I’ll get it done as soon as this busy period is over.
In the new version, the node offloading implementation differs slightly from what’s described in the paper. Initially, we tried offloading all nodes at once, but we later realized this approach only works well under sufficient bandwidth. In low-bandwidth environments, offloading too many nodes simultaneously causes channel congestion, which significantly increases communication time and leads to inaccurate scheduling decisions. This issue wasn’t apparent in our lab’s high-power router setup but emerged clearly when we tested in a low-power experimental environment. Therefore, we switched to an iterative offloading strategy, which allows us to observe how each offloading step affects communication time—though it does increase the total time needed to reach the final schedule.
Another issue is the inaccuracy in communication time estimation. To be honest, I’m still quite unfamiliar with communication modeling. Most papers I’ve read estimate communication time using analytical formulas. Given the tight submission deadline, I only did a quick test using linear regression and used that as a placeholder.I’m still actively working on this research direction, and I definitely plan to address this problem properly. Once I develop a better method, I’ll update the code accordingly.







