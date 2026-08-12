# roboterarm_ros2 – ROS2 Foxy Interface

ROS2 Node für den 6-Achs Roboterarm mit ESS17-RS Motoren über Modbus RTU.

## Architektur

```
ROS2 Ecosystem                    Hardware
─────────────────────────────────────────────────
 MoveIt2 / rviz2 / Nav2          
        │                         
  [joint_command]  [joint_states] 
        │                ▲        
        ▼                │        
┌─────────────────────────────┐  
│     roboterarm_node         │  
│  (ROS2 ↔ RobotController)  │  
└─────────────┬───────────────┘  
              │ Python import     
┌─────────────▼───────────────┐  
│     host/robot_controller   │  
│     host/motor.py           │  
│     host/modbus_comm.py     │  
└─────────────┬───────────────┘  
              │ Modbus RTU       
        [USB-RS485 Adapter]      
              │ RS485 Bus        
    ┌────┬────┼────┬────┬────┐  
    M1   M2   M3   M4   M5   M6  (ESS17-RS)
```

## Build

```bash
cd ~/roboterarm/ros2_ws
colcon build --packages-select roboterarm_ros2
source install/setup.bash
```

## Verwendung

### Node starten
```bash
# Standard (manuell verbinden)
ros2 launch roboterarm_ros2 roboterarm_launch.py

# Mit Auto-Connect und höherer Geschwindigkeit
ros2 launch roboterarm_ros2 roboterarm_launch.py auto_connect:=true speed_deg_s:=45.0

# Mit Parameter-Datei aus dem Workspace
ros2 run roboterarm_ros2 robot_node --ros-args --params-file \
  src/roboterarm_ros2/config/roboterarm_params.yaml
```

### Services aufrufen
```bash
# Verbindung zu allen sechs ESS-RS Antrieben aufbauen
ros2 service call /roboterarm_node/connect std_srvs/srv/Trigger

# Motoren aktivieren
ros2 service call /roboterarm_node/enable std_srvs/srv/Trigger

# Referenzfahrt
ros2 service call /roboterarm_node/home std_srvs/srv/Trigger

# Normaler Stop
ros2 service call /roboterarm_node/stop std_srvs/srv/Trigger

# NOTAUS
ros2 service call /roboterarm_node/emergency_stop std_srvs/srv/Trigger

# Alarm löschen
ros2 service call /roboterarm_node/clear_error std_srvs/srv/Trigger
```

### Topics abhören
```bash
# Gelenkwinkel (rad)
ros2 topic echo /roboterarm_node/joint_states

# TCP-Position (m)
ros2 topic echo /roboterarm_node/tcp_position

# Zustandsautomat
ros2 topic echo /roboterarm_node/robot_state
```

### Gelenkbefehle senden
```bash
# Mit dem Helper-Tool (Eingabe in GRAD)
ros2 run roboterarm_ros2 joint_commander -- 0 -45 30 0 0 0

# Direkt als Topic (Eingabe in RADIANT!)
ros2 topic pub --once /roboterarm_node/joint_command sensor_msgs/msg/JointState \
  "{name: [J1, J2, J3, J4, J5, J6], position: [0.0, -0.785, 0.524, 0.0, 0.0, 0.0]}"
```

> Vor `~/home` den Origin-/Homing-Eingang jedes ESS-RS im Treiber konfigurieren
> und anschließend `homing.external_input_confirmed: true` setzen. Der Node
> verweigert die Referenzfahrt bis zu dieser expliziten Freigabe.

## Topics & Services Übersicht

| Typ | Name | Msg-Type | Beschreibung |
|-----|------|----------|--------------|
| Pub | ~/joint_states | sensor_msgs/JointState | Ist-Winkel (rad, 10Hz) |
| Pub | ~/tcp_position | geometry_msgs/PointStamped | TCP xyz (m) |
| Pub | ~/robot_state | std_msgs/String | State Machine Status |
| Sub | ~/joint_command | sensor_msgs/JointState | Zielwinkel (rad) |
| Sub | ~/cartesian_command | geometry_msgs/PointStamped | Ziel xyz (m) |
| Srv | ~/connect | std_srvs/Trigger | RS485-Verbindung aufbauen |
| Srv | ~/enable | std_srvs/Trigger | Motoren ein |
| Srv | ~/disable | std_srvs/Trigger | Motoren aus |
| Srv | ~/home | std_srvs/Trigger | Referenzfahrt |
| Srv | ~/stop | std_srvs/Trigger | Normal-Stop |
| Srv | ~/emergency_stop | std_srvs/Trigger | NOTAUS |
| Srv | ~/clear_error | std_srvs/Trigger | Alarm löschen |

## Typischer Workflow

1. Node starten: `ros2 launch roboterarm_ros2 roboterarm_launch.py`
2. Verbinden: `ros2 service call .../connect std_srvs/srv/Trigger`
3. Motoren ein: `ros2 service call .../enable std_srvs/srv/Trigger`
4. Homing: `ros2 service call .../home std_srvs/srv/Trigger` (startet asynchron)
5. Fahren: `ros2 run roboterarm_ros2 joint_commander -- 45 0 0 0 0 0`
6. Stop/Beenden: `ros2 service call .../stop std_srvs/srv/Trigger`
