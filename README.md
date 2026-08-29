# Control de turtlesim con tres modos de operacion

Solucion en ROS 2 y Python para la practica final de la guia ROS2 Part 2.

## Modos

1. **Manual:** el controlador deja de publicar continuamente en
   `/turtle1/cmd_vel`, de modo que `turtlesim_teleop_key` o RQT puedan mover la
   tortuga.
2. **Circulos:** publica velocidad lineal y angular constantes. La direccion se
   selecciona con el servicio `/set_mode`.
3. **Trayectoria:** una accion conduce la tortuga por tres puntos, publica
   realimentacion y admite cancelacion. Al terminar vuelve automaticamente a
   manual.

El modo actual se publica en `/current_mode`.

## Construccion

Copie las carpetas `turtlesim_mode_interfaces` y `turtlesim_modes` dentro de
`~/ros2_ws/src` y ejecute:

```bash
cd ~/ros2_ws
source /opt/ros/kilted/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select turtlesim_mode_interfaces turtlesim_modes
source install/setup.bash
```

Si su distribucion no es Kilted, cambie `kilted` por el nombre instalado.

## Ejecucion

Terminal 1:

```bash
source /opt/ros/kilted/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch turtlesim_modes system.launch.py
```

Terminal 2, observacion del modo:

```bash
source /opt/ros/kilted/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 topic echo /current_mode
```

### Manual

Terminal 3:

```bash
source /opt/ros/kilted/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 service call /set_mode turtlesim_mode_interfaces/srv/SetMode "{mode: 0, clockwise: false}"
ros2 run turtlesim turtlesim_teleop_key
```

### Circulo antihorario

```bash
ros2 service call /set_mode turtlesim_mode_interfaces/srv/SetMode "{mode: 1, clockwise: false}"
```

### Circulo horario

```bash
ros2 service call /set_mode turtlesim_mode_interfaces/srv/SetMode "{mode: 1, clockwise: true}"
```

### Trayectoria de tres puntos

Primero se puede seleccionar el modo de espera:

```bash
ros2 service call /set_mode turtlesim_mode_interfaces/srv/SetMode "{mode: 2, clockwise: false}"
```

Luego se envia la meta:

```bash
ros2 action send_goal /follow_trajectory turtlesim_mode_interfaces/action/FollowTrajectory "{x: [2.0, 8.5, 5.5], y: [2.0, 2.0, 8.5]}" --feedback
```

Para demostrar la cancelacion, repita la accion y presione `Ctrl+C` antes de
que llegue al tercer punto. Para demostrar el final correcto, dejela terminar:
el resultado debe indicar `completed: true` y `/current_mode` debe volver a
`MANUAL`.

## Comandos de evidencia

```bash
ros2 node list
ros2 topic list
ros2 service list
ros2 action list
ros2 node info /turtlesim_mode_controller
rqt_graph
```

