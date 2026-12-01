# Comandos de ejecución – Nexo (MentorPi A1)

Guía rápida para levantar el robot. Cada terminal empieza con `nexo`, que carga ROS 2 y los workspaces y pone `ROS_DOMAIN_ID=3`.

```bash
alias nexo='source /opt/ros/humble/setup.zsh && source ~/ros2_ws/install/setup.zsh && source ~/shared/nexo_ws/install/setup.zsh && export ROS_DOMAIN_ID=3'
```

> Hay dos modos de operación: **Navegación** (Nav2, misión autónoma, menú) y **MATLAB** (red neuronal por TCP). **No se levantan al mismo tiempo.** Para cambiar de modo, haz la [limpieza](#limpieza) o reinicia el robot.

---

## Modo navegación

### Sistema base y mapa (5 terminales)

**Terminal 1: robot + Nav2 con el mapa**
```bash
primera vez 
nexo
~/.stop_ros.sh
ros2 launch nexo_mentorpi nexo_nav.launch.py use_teb:=true 2>&1 | tee ~/shared/nav_log.txt

ya despues
nexo
ros2 launch nexo_mentorpi nexo_nav.launch.py use_teb:=true 2>&1 | tee ~/shared/nav_log.txt

```

**Terminal 2: scan_fixer** (en los primeros 10 s)
```bash
nexo
cd ~/shared && python3 scan_fixer.py
```

**Terminal 3: rf2o, odometría por láser** (enseguida; el EKF depende de ella)
```bash
nexo
ros2 launch ~/shared/rf2o_scan_fixed.launch.py
```

**Terminal 4: rosbridge (Foxglove)**
```bash
nexo
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

**Terminal 5: path_relay (ruta visible en Foxglove)**
```bash
nexo
cd ~/shared && python3 path_relay.py
```

### Verificar (a los ~40 s)
```bash
nexo
grep "Loading yaml" ~/shared/nav_log.txt          # map_equipo3_alamcen_zona.yaml
ros2 lifecycle get /bt_navigator                   # active [3]
ros2 node list | sort | uniq -d                    # vacío (o solo /rf2o_laser_odometry)
ros2 topic hz /scan_fixed --window 10              # ~10 Hz (Ctrl+C)
uptime                                             # load average < 4
```

**Foxglove:** conectar a `ws://<IP_DEL_ROBOT>:9090`. Suscribirse a `/map`, `/global_costmap/costmap`, `/scan_fixed` y `/plan_viz`. Poner el robot en AGV Pool (0, 0) mirando a +x y confirmar que el láser coincide con las paredes. Si no coincide, usar **2D Pose Estimate**.

### Nodos del proyecto

**Terminal 6: batería**
```bash
nexo
ros2 run nexo_mentorpi battery_manager
```

**Terminal 7: ubicación y telemetría**
```bash
nexo
ros2 run nexo_mentorpi location_manager
```

**Terminal 8: modo de operación** (solo uno)

| Modo | Comando |
|---|---|
| Autónomo | `ros2 run nexo_mentorpi mision_autonoma 2>&1 \| tee ~/shared/mision_log.txt` |
| Manual (menú de estaciones) | `ros2 run nexo_mentorpi smac_navigator` |

**Terminales 9 y 10: puentes MQTT con FT Optix** (opcional)
```bash
nexo
ros2 run nexo_mqtt mqtt_to_ros
```
```bash
nexo
ros2 run nexo_mqtt ros_to_mqtt
```

**Terminal 11: monitor de la misión**
```bash
nexo
ros2 topic echo /nexo/mission/event --field data
```

### Órdenes a la misión sin FT Optix
```bash
nexo
ros2 topic pub --once /task std_msgs/msg/Int32 "{data: 2}"              # pedido: objeto 1, 2 o 3
ros2 topic pub --once /task std_msgs/msg/Int32 "{data: 4}"              # regresar a AGV Pool
ros2 topic pub --once /instruct std_msgs/msg/String "{data: pausa}"
ros2 topic pub --once /instruct std_msgs/msg/String "{data: reanudar}"  # también sale de AGV Pool
ros2 topic pub --once /instruct std_msgs/msg/String "{data: cargado}"   # terminar la carga
```

### Paro de emergencia
```bash
nexo
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"; ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"; ros2 topic pub -w 1 -t 5 /cmd_vel geometry_msgs/msg/Twist "{}"
```
Para liberar: `ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"`

### Si algo falla
```bash
grep -E "\[(controller_server|planner_server|bt_navigator|behavior_server)\]" ~/shared/nav_log.txt | grep -E "WARN|ERROR" | tail -30
grep -E "EVENTO|ESTADO" ~/shared/mision_log.txt | tail -30
```

---

## Modo MATLAB (red neuronal por TCP)

Solo robot + localización: sin planner ni controlador de Nav2.

**Terminal 1: robot + mapa + AMCL**
```bash
nexo
stop_ros
ros2 launch ~/shared/nexo_loc.launch.py
```

**Terminal 2: scan_fixer**
```bash
nexo
cd ~/shared && python3 scan_fixer.py
```

**Terminal 3: rf2o**
```bash
nexo
ros2 launch ~/shared/rf2o_scan_fixed.launch.py
```

**Terminal 4: rosbridge (Foxglove)**
```bash
nexo
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

**Terminal 5: puente TCP con MATLAB** (telemetría en el puerto 5055, control en el 5057)
```bash
nexo
python3 ~/shared/matlab_bridge.py
```

### Verificar
```bash
nexo
ros2 topic hz /scan_raw --window 10                   # ~10 Hz, sin errores del LD19 en la Terminal 1
ros2 topic hz /odom_rf2o --window 10                  # ~10 Hz
ros2 run tf2_ros tf2_echo map base_footprint          # pose dentro del mapa
ros2 topic info /controller/cmd_vel -v | grep -E "Node name|count"
```
Poner la pose en Foxglove con **2D Pose Estimate** antes de conectar MATLAB. Detalles del protocolo en [`README_matlab_bridge.md`](README_matlab_bridge.md).

---

## Limpieza

Usarla al cambiar de modo o si quedan procesos colgados (rosbridge con "Address already in use", LiDAR con timeouts, nodos duplicados):
```bash
nexo
stop_ros
ros2 daemon stop
pkill -9 -f mision_autonoma; pkill -9 -f smac_navigator; pkill -9 -f matlab_bridge
pkill -9 -f location_manager; pkill -9 -f battery_manager; pkill -9 -f mqtt_to_ros; pkill -9 -f ros_to_mqtt
pkill -9 -f scan_fixer; pkill -9 -f path_relay; pkill -9 -f rf2o; pkill -9 -f rosbridge; pkill -9 -f rosapi
pkill -9 -f ldlidar; pkill -9 -f ekf_node; pkill -9 -f odom_publisher; pkill -9 -f ros_robot_controller
pkill -9 -f amcl; pkill -9 -f map_server; pkill -9 -f lifecycle_manager; pkill -9 -f component_container
pkill -9 -f robot_state_publisher; pkill -9 -f joint_state_publisher; pkill -9 -f static_transform_publisher
pkill -9 -f joy_node; pkill -9 -f joystick_control; pkill -9 -f ascamera; pkill -9 -f complementary_filter; pkill -9 -f apply_calib
pkill -9 -f "ros2 launch"
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
ps -ef | grep -E "ldlidar|ekf_node|rosbridge|odom_publisher|rf2o|amcl" | grep -v grep   # no debe imprimir nada
```
Si sigue apareciendo algo, apaga y prende el robot.

---

## Compilar (después de cambiar yaml, mapas, launch o setup.py)
```bash
nexo
cd ~/shared/nexo_ws
colcon build --symlink-install --packages-select nexo_mentorpi nexo_mqtt
source install/setup.zsh
ros2 pkg executables nexo_mentorpi    # battery_manager, location_manager, mision_autonoma, smac_navigator
```
Los `.py` de los nodos no necesitan recompilar; los `yaml`, mapas y launch sí, porque se copian a `install/`.
