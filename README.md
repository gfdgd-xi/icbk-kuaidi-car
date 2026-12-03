# ICBK 快递小车 Demo

运行服务端：  

```bash
ros2 launch kuaidi_cpp kuaidi_cpp_launch.py
```

下单：  

```bash
ros2 run kuaidi_cpp client 3 2  # x,y 坐标，只支持int/float类型
```

rqt_graph:  
![rqt_graph](imgs/rqt_graph.jpg)

下单demo：  
![服务下单成功](imgs/xiadan.jpg)

rviz2：  
![rviz2](imgs/rviz2.jpg)

## 节点说明

- `/robot_driver`(`src/robot.cpp`)：用于模拟机器人运动、发送TF信息、计算获取发送机器人位置信息的节点  
- `/xiadan_client`(`src/client.cpp`，服务端)：用于处理客户端请求，处理收集的位置信息，计算处理机器人的运动速度、旋转速度、判断是否到达目的地、发送签收信号等的节点  
- `/xiadan_client`(`src/client.cpp`，客户端)：用于向服务端 `/xiadan` 发送请求与从服务端获取数据的节点  

## 工程结构

程序结构整体分为三部分、用于模拟机器人本体的 `robot.cpp`、作为服务端处理机器人数据并指挥的 `xiadan.cpp` 以及用于发送坐标的 `client.cpp`，分别对应上面的 3 个节点  
3 个 结构相互分离，不会跨级进行数据交换（如客户端结点直接和机器人节点节点进行通讯），避免因为过度耦合后期维护产生混乱  
程序是从机器人节点逐步封装细节，封装到客户端，每个节点只需要按照分内之事正确处理数据与响应接口，即可继续让项目working  

