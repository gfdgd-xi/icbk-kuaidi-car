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
