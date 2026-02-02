# Índice

- [1. Introducción](#1-Introducción)

- [2. Modelo URDF Dron](#2-Modelo-URDF-Dron)
   - [2.1. Primer Modelo](#21-Primer-Modelo)
   - [2.2. Plugins](#22-Plugins)

- [3. Plugins Gazebo-ROS2](#3-Plugins-Gazebo-ROS2)
   - [3.1. Actuadores](#31-Actuadores)
   - [3.2. Ground Truth](#32-Ground-Truth)
   - [3.3. Sensores](#33-Sensores)

- [4. Control Trayectoria del Dron](#4-Control-Trayectoria-del-Dron)
   - [4.1. Generar la Trayectoria](#41-Generar-la-Trayectoria)
   - [4.2. Matemáticas Control](#42-Matemáticas-Control)
   - [4.3. Implementación Nodos ROS2](#43-Implementación-Nodos-ROS2)
   - [4.4. Simulación](#44-Simulación)

- [5. Uso de Cámara](#5-Uso-de-Cámara)
   - [5.1. Monocular](#51-Monocular)
   - [5.2. Estéreo](#52-Estéreo)

- [6. ORB-SLAM](#6-ORB-SLAM)

- [7. Nube de Puntos](#7-Nube-de-Puntos)
   - [7.1. Mapa de Profundidad](#71-Mapa-de-Profundidad)
   - [7.2. Nube de Puntos](#72-Nube-de-Puntos)
   - [7.3. Protocolo Anti-Huecos](#73-Protocolo-Anti-Huecos)

- [8. Tratamiento Nube de Puntos](#8-Tratamiento-Nube-de-Puntos)

- [9. MultiDron](#9-MultiDron)
   - [9.1. Generación](#91-Generación)
   - [9.2. Mapa Conjunto](#92-Mapa-Conjunto)

- [10. Implementación Real](#10-Implementación-Real)
   - [10.1. Componentes](#101-Componentes)
   - [10.2. Protocolo Anti-Huecos](#102-Protocolo-Anti-Huecos)
   - [10.3. MultiDron](103-MultiDron)


# 1. Introducción

# 2. Modelo URDF Dron
## 2.1. Primer Modelo
### 2.1.1. Archivo YAML
La idea es utilizar un archivo ```.yaml``` para poder cambiar los parámetros físicos del dron (tamaños, masas, colores...) de manera sencilla. 

Este es el resultado ([xacro_dron.yaml](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/config/xacro_dron.yaml)). [Bibliografía](https://github.com/IvanCS-Chenfu/ROS2/wiki/Par%C3%A1metros).
```yaml
generador_URDF:
  ros__parameters:
    fisico.cuerpo.dim: [0.2, 0.2, 0.05] # [x, y, z] en metros
    fisico.cuerpo.color: "White"      # Empezando en mayúscula

    fisico.cuerpo.masa: 1.0             # en kg
    fisico.cuerpo.matriz_inercia: [1e-4, 1e-4, 1e-4, 0.0, 0.0, 0.0]  # [ixx, iyy izz, ixy, ixz, iyz]

    fisico.brazos.numero: 4           # 4, 6 u 8
    fisico.brazos.grados: 45.0        # grados respecto al frente 
    fisico.brazos.dim: [0.25, 0.01]     # longitud (respecto al centro del cuerpo) y radio en metros
    fisico.brazos.color: "Gray"       # Empezando en mayúscula

    fisico.brazos.masa: 0.05          # en kg
    fisico.brazos.matriz_inercia: [1e-5, 1e-5, 1e-5, 0.0, 0.0, 0.0]  # [ixx, iyy izz, ixy, ixz, iyz]
    
    fisico.motores.dim: [0.02, 0.02]     # altura y radio en metros
    fisico.motores.color: "Green"       # Empezando en mayúscula

    fisico.motores.masa: 0.05         # en kg
    fisico.motores.matriz_inercia: [1e-5, 1e-5, 1e-5, 0.0, 0.0, 0.0] # [ixx, iyy izz, ixy, ixz, iyz]
```

### 2.1.2. Archivo Launch
Estos parámetros se pasan al [nodo generador](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/generar_URDF/generador_URDF.cpp) (el cual genera el modelo URDF del dron en Gazebo) mediante el archivo [launch](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/launch/generar_dron.launch.py). [Bibliografía](https://github.com/IvanCS-Chenfu/ROS2/wiki/Archivo-Launch).

```python
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    
    params_file = PathJoinSubstitution  ([
                                            FindPackageShare('mi_TFG'), 'config', 'xacro_dron.yaml'
                                        ])

    
    return LaunchDescription([

        # Lanzar Gazebo con el mundo
        ExecuteProcess(
            cmd=[
                'gazebo',
                '--verbose',
                '-s', 'libgazebo_ros_factory.so'
            ],
            output='screen'
        ),
        
        # Lanzar el nodo que inserta el robot
        Node(
            package='mi_TFG',
            executable='generador_URDF',
            name='generador_URDF',
            output='screen',
            parameters=[params_file]
        )
    ])
```

### 2.1.3. Nodo Generador
El [nodo generador](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/generar_URDF/generador_URDF.cpp) obtiene  el archivo ```.xml``` y tras obtener los parámetros del archivo ```.yaml```, se los pasa al ```.xml``` como argumentos. [Bibliografía](https://github.com/IvanCS-Chenfu/Gazebo/wiki/URDF#4-Utilizar-datos-ROS2)

```cpp
// Declarar parámetro (tipo, nombre, valor por defecto)
this->declare_parameter<std::vector<double>>("fisico.cuerpo.dim", {0.2, 0.2, 0.05});
this->declare_parameter<std::string>( "fisico.cuerpo.color", "White");
this->declare_parameter<double>("fisico.cuerpo.masa", 1.0);
this->declare_parameter<std::vector<double>>("fisico.cuerpo.matriz_inercia", {1e-4, 1e-4, 1e-4, 0.0, 0.0, 0.0});

this->declare_parameter<int>("fisico.brazos.numero", 4);
this->declare_parameter<double>("fisico.brazos.grados", 45.0);
this->declare_parameter<std::vector<double>>("fisico.brazos.dim", {0.2, 0.01});
this->declare_parameter<std::string>( "fisico.brazos.color", "Gray");
this->declare_parameter<double>("fisico.brazos.masa", 0.05);
this->declare_parameter<std::vector<double>>("fisico.brazos.matriz_inercia", {1e-5, 1e-5, 1e-5, 0.0, 0.0, 0.0});

this->declare_parameter<std::vector<double>>("fisico.motores.dim", {0.02, 0.02});
this->declare_parameter<std::string>( "fisico.motores.color", "Red");
this->declare_parameter<double>("fisico.motores.masa", 0.05);
this->declare_parameter<std::vector<double>>("fisico.motores.matriz_inercia", {1e-5, 1e-5, 1e-5, 0.0, 0.0, 0.0});

// Obtener parámetro (decir tipo)
fisico_cuerpo_dim = this->get_parameter("fisico.cuerpo.dim").as_double_array();
fisico_cuerpo_color = this->get_parameter("fisico.cuerpo.color").as_string();
fisico_cuerpo_masa = this->get_parameter("fisico.cuerpo.masa").as_double();
fisico_cuerpo_matriz_inercia = this->get_parameter("fisico.cuerpo.matriz_inercia").as_double_array();

fisico_brazos_numero = this->get_parameter("fisico.brazos.numero").as_int();
fisico_brazos_grados = this->get_parameter("fisico.brazos.grados").as_double();
fisico_brazos_dim = this->get_parameter("fisico.brazos.dim").as_double_array();
fisico_brazos_color = this->get_parameter("fisico.brazos.color").as_string();
fisico_brazos_masa = this->get_parameter("fisico.brazos.masa").as_double();
fisico_brazos_matriz_inercia = this->get_parameter("fisico.brazos.matriz_inercia").as_double_array();

fisico_motores_dim = this->get_parameter("fisico.motores.dim").as_double_array();
fisico_motores_color = this->get_parameter("fisico.motores.color").as_string();
fisico_motores_masa = this->get_parameter("fisico.motores.masa").as_double();
fisico_motores_matriz_inercia = this->get_parameter("fisico.motores.matriz_inercia").as_double_array();
```

```cpp
std::string nombre_paquete = "mi_TFG";         // Nombre del paquete
std::string ruta_xacro = "/urdf/dron.xacro";       // Path del .xacro

std::string xacro_path = ament_index_cpp::get_package_share_directory(nombre_paquete) + ruta_xacro;

 // Añadimos argumentos al archvo .xacro
std::ostringstream args;
args << " fisico_cuerpo_dim:=" << "\"" << fisico_cuerpo_dim[0] << " " << fisico_cuerpo_dim[1] << " " << fisico_cuerpo_dim[2] << "\""
     << " fisico_cuerpo_color:=" << fisico_cuerpo_color
     << " fisico_cuerpo_masa:=" << fisico_cuerpo_masa
     << " fisico_cuerpo_matriz_inercia:=" << "\"" << fisico_cuerpo_matriz_inercia[0] << " " << fisico_cuerpo_matriz_inercia[1] << " " << fisico_cuerpo_matriz_inercia[2] << " " << fisico_cuerpo_matriz_inercia[3] << " " << fisico_cuerpo_matriz_inercia[4] << " " << fisico_cuerpo_matriz_inercia[5] << "\""
     << " fisico_brazos_numero:=" << fisico_brazos_numero
     << " fisico_brazos_grados:=" << fisico_brazos_grados
     << " fisico_brazos_dim:=" << "\"" << fisico_brazos_dim[0] << " " << fisico_brazos_dim[1] << "\""
     << " fisico_brazos_color:=" << fisico_brazos_color
     << " fisico_brazos_masa:=" << fisico_brazos_masa
     << " fisico_brazos_matriz_inercia:=" << "\"" << fisico_brazos_matriz_inercia[0] << " " << fisico_brazos_matriz_inercia[1] << " " << fisico_brazos_matriz_inercia[2] << " " << fisico_brazos_matriz_inercia[3] << " " << fisico_brazos_matriz_inercia[4] << " " << fisico_brazos_matriz_inercia[5] << "\""
     << " fisico_motores_dim:=" << "\"" << fisico_motores_dim[0] << " " << fisico_motores_dim[1] << "\""
     << " fisico_motores_color:=" << fisico_motores_color
     << " fisico_motores_masa:=" << fisico_motores_masa
     << " fisico_motores_matriz_inercia:=" << "\"" << fisico_motores_matriz_inercia[0] << " " << fisico_motores_matriz_inercia[1] << " " << fisico_motores_matriz_inercia[2] << " " << fisico_motores_matriz_inercia[3] << " " << fisico_motores_matriz_inercia[4] << " " << fisico_motores_matriz_inercia[5] << "\"";

std::string command = "xacro " + xacro_path + args.str();      // Ejecutamos el procesador xacro por terminal
```

### 2.1.4. Archivo XACRO
Finalmente el archivo [dron.xacro](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/urdf/dron.xacro) obtiene los argumentos del [nodo generador](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/generar_URDF/generador_URDF.cpp) para ser utilizados. [Bibliografía](https://github.com/IvanCS-Chenfu/Gazebo/wiki/URDF).
```xml
<!-- Propiedades Obtenidas desde "generador_URDF" -->
<xacro:arg name="fisico_cuerpo_dim" default="0.2 0.2 0.05"/>
<xacro:arg name="fisico_cuerpo_color" default="White"/>
<xacro:arg name="fisico_cuerpo_masa" default="1.0"/>
<xacro:arg name="fisico_cuerpo_matriz_inercia" default="1e-4 1e-4 1e-4 0 0 0"/>

<xacro:arg name="fisico_brazos_numero" default="4"/>
<xacro:arg name="fisico_brazos_grados" default="45"/>
<xacro:arg name="fisico_brazos_dim" default="0.2 0.01"/>
<xacro:arg name="fisico_brazos_color" default="Gray"/>
<xacro:arg name="fisico_brazos_masa" default="0.05"/>
<xacro:arg name="fisico_brazos_matriz_inercia" default="1e-5 1e-5 1e-5 0 0 0"/>

<xacro:arg name="fisico_motores_dim" default="0.02 0.02"/>
<xacro:arg name="fisico_motores_color" default="Red"/>
<xacro:arg name="fisico_motores_masa" default="0.05"/>
<xacro:arg name="fisico_motores_matriz_inercia" default="1e-5 1e-5 1e-5 0 0 0"/>

<!-- Se pasa a propiedad para poder hacer cálculos con ella -->
<xacro:property name="fisico_cuerpo_dim" value="$(arg fisico_cuerpo_dim)"/>
<xacro:property name="fisico_cuerpo_color" value="$(arg fisico_cuerpo_color)"/>
<xacro:property name="fisico_cuerpo_masa" value="$(arg fisico_cuerpo_masa)"/>
<xacro:property name="fisico_cuerpo_matriz_inercia" value="$(arg fisico_cuerpo_matriz_inercia)"/>

<xacro:property name="fisico_brazos_numero" value="$(arg fisico_brazos_numero)"/>
<xacro:property name="fisico_brazos_grados" value="$(arg fisico_brazos_grados)"/>
<xacro:property name="fisico_brazos_dim" value="$(arg fisico_brazos_dim)"/>
<xacro:property name="fisico_brazos_color" value="$(arg fisico_brazos_color)"/>
<xacro:property name="fisico_brazos_masa" value="$(arg fisico_brazos_masa)"/>
<xacro:property name="fisico_brazos_matriz_inercia" value="$(arg fisico_brazos_matriz_inercia)"/>

<xacro:property name="fisico_motores_dim" value="$(arg fisico_motores_dim)"/>
<xacro:property name="fisico_motores_color" value="$(arg fisico_motores_color)"/>
<xacro:property name="fisico_motores_masa" value="$(arg fisico_motores_masa)"/>
<xacro:property name="fisico_motores_matriz_inercia" value="$(arg fisico_motores_matriz_inercia)"/>
```

Se crea una macro por cada "Link" y por cada "Joint" de los brazos y se utilizan en una macro conjunta.
```xml
<xacro:macro name="brazo_total" params="name yaw">
    <xacro:property name="ox" value="${0.5 * float(fisico_brazos_dim.split()[0]) * cos(yaw)}"/>
    <xacro:property name="oy" value="${0.5 * float(fisico_brazos_dim.split()[0]) * sin(yaw)}"/>

    <xacro:link_arm name="${name}"/>
    <xacro:joint_cuerpo_brazo name="${name}" xyz="${ox} ${oy} 0" rpy="0 ${pi/2} ${yaw}"/>
    <xacro:link_motor name="${name}"/>
    <xacro:joint_brazo_motor name="${name}" xyz="${0.5 * (-float(fisico_motores_dim.split()[0]) - float(fisico_brazos_dim.split()[1]))} 0 ${0.5 * float(fisico_brazos_dim.split()[0])}" rpy="0 ${-pi/2} 0"/>
</xacro:macro>
```

Dependiendo del número de brazos queridos por dron, se utilizará una de estas macros.
```xml
<xacro:if value="${fisico_brazos_numero == 4}">
    <xacro:brazo_total name="arriba_izquierda" yaw="${fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="abajo_izquierda" yaw="${pi - fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="abajo_derecha" yaw="${pi + fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="arriba_derecha" yaw="${- fisico_brazos_grados/180*pi}"/>
</xacro:if>

<!-- MACRO 6 Brazos -->
<xacro:if value="${fisico_brazos_numero == 6}">
    <xacro:brazo_total name="arriba_izquierda" yaw="${fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="izquierda" yaw="${pi/2}"/>
    <xacro:brazo_total name="abajo_izquierda" yaw="${pi - fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="abajo_derecha" yaw="${pi + fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="derecha" yaw="${-pi/2}"/>
    <xacro:brazo_total name="arriba_derecha" yaw="${- fisico_brazos_grados/180*pi}"/>
</xacro:if>

<!-- MACRO 8 Brazos -->
<xacro:if value="${fisico_brazos_numero == 8}">
    <xacro:brazo_total name="arriba" yaw="0"/>
    <xacro:brazo_total name="arriba_izquierda" yaw="${fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="izquierda" yaw="${pi/2}"/>
    <xacro:brazo_total name="abajo_izquierda" yaw="${pi - fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="abajo" yaw="${pi}"/>
    <xacro:brazo_total name="abajo_derecha" yaw="${pi + fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="derecha" yaw="${-pi/2}"/>
    <xacro:brazo_total name="arriba_derecha" yaw="${- fisico_brazos_grados/180*pi}"/>
</xacro:if>
```

<p align="center">
   <img height="150" alt="image" src="https://github.com/user-attachments/assets/af990941-855f-4920-b360-84760645a703" />
   <img height="150" alt="image" src="https://github.com/user-attachments/assets/547c8565-b410-4a7c-8c23-00abc1448206" />
   <img height="150" alt="image" src="https://github.com/user-attachments/assets/78031d99-03e7-4d2a-a9b9-61b37b7d4e1b" />
</p>


## 2.2. Plugins

# 3. Plugins Gazebo-ROS2
## 3.1. Actuadores
## 3.2. Ground Truth
## 3.3. Sensores

# 4. Control Trayectoria del Dron
## 4.1. Generar la Trayectoria
### 4.1.1. Polinomio Cúbico
### 4.1.2. Perfil Trapezoidal de Velocidades

## 4.2. Matemáticas Control
### 4.2.1. Datos Iniciales
Se utilizarán matrices para todo el cálculo. Los datos necesarios a obtener serán:
- Posición Actual

$$
x =
\begin{matrix}
x \\
y \\
z
\end{matrix}
$$

- Posición Deseada, dada por la Trayectoria a Seguir (acción).

$$
x_d =
\begin{matrix}
x_d \\
y_d \\
z_d
\end{matrix}
$$

- Velociadad Actual

$$
\dot{x} =
\begin{matrix}
\dot{x} \\
\dot{y} \\
\dot{z}
\end{matrix}
$$

- Velocidad Deseada, dada por la Trayectoria a Seguir (acción).

$$
\dot{x_d} =
\begin{matrix}
\dot{x_d} \\
\dot{y_d} \\
\dot{z_d}
\end{matrix}
$$

- Aceleración Deseada, dada por la Trayectoria a Seguir (acción).

$$
a_d =
\begin{matrix}
\ddot{x_d} \\
\ddot{y_d} \\
\ddot{z_d}
\end{matrix}
$$

- Jerk Deseada, dada por la Trayectoria a Seguir (acción).

$$
j_d =
\begin{matrix}
\dddot{x_d} \\
\dddot{y_d} \\
\dddot{z_d}
\end{matrix}
$$

- Matriz de Rotación Actual

$$
R =
\begin{matrix}
r11 & r12 & r13 \\ 
r21 & r22 & r23 \\ 
r31 & r32 & r33 
\end{matrix}
$$

### 4.2.2. Cálculo de la Fuerza dada por los Motores del Dron
$$
F = m*g
$$

$$
e_p = x - x_d
$$

$$
e_v = \dot{x} - \dot{x_d}
$$

- La fuerza deseada depende de los errores en posición y velocidad (si no estoy donde quiero, quiero una fuerza que me lleve a donde quiero). Si la aceleraćión es 0, se necesitará una fuerza que compense la gravedad (por eso se suma la $g$).

$$
F_d = -K_p * e_p - K_v * e_v + m * (a_d + g)
$$

- La fuerza total dada por los motores es independiente del ángulo querido (los motores solo hace fuerza hacia arriba).

$$
T = mod(F_d * R)
$$

### 4.2.3. Obtención de la Matriz de Rotación Deseada
- El eje {z} querido, es el aquel que coincida con la fuerza deseada:

$$
{eje}_{zd} = F / mod(F) 
$$

- $a_{yaw}$ es un vector el cual hace que el eje {x} apunte en la dirección dada por $yaw$ (siempre que el eje {z} no haya cambiado).

$$
a_{yaw} =
\begin{matrix}
cos(yaw_d) \\
sin(yaw_d) \\
0
\end{matrix}
$$

- Perpendicular a ${eje}_{zd}$ y a $a_{yaw}$ está ${eje}_{yd}$. $a_{yaw}$ y ${eje}_{zd}$ no son perpendiculares, por eso $a_{yaw}$ no es ${eje}_{xd}$.

$$
{eje}_{yd} = \frac{{eje}_{zd} \times a_{yaw}}{mod({eje}_{zd} \times a_{yaw})}
$$

- Perpendicular a ambos ejes, se encuentra ${eje}_{xd}$

$$
{eje}_{xd} = {eje}_{yd} \times {eje}_{zd}
$$

- Finalmente la matriz de rotación deseada es:

$$
R_d =
\begin{matrix}
{eje}_{xd} & {eje}_{yd} & {eje}_{zd}
\end{matrix}
$$

### 4.2.4. Derivación de las matrices 
Aquí son muchas matemáticas y productos de matrices que no llego a entender.

En la imagen: $b_{1d} = {eje}_{xd}$, $b_{2d} = {eje}_{yd}$, y $b_{3d} = {eje}_{zd}$

<p align="center">
   <img width="986" height="398" alt="image" src="https://github.com/user-attachments/assets/c2f1538c-cf33-4a06-afb7-5abf04387996" />
</p>

Finalmente:
$$
\dot{R_d} =
\begin{matrix}
\dot{b_{1d}} & \dot{b_{2d}} & \dot{b_{3d}}
\end{matrix}
$$

$$
\ddot{R_d} =
\begin{matrix}
\ddot{b_{1d}} & \ddot{b_{2d}} & \ddot{b_{3d}}
\end{matrix}
$$

### 4.2.5. Cálculo del Torque querido Motores del Dron
<p align="center">
   <img width="778" height="461" alt="image" src="https://github.com/user-attachments/assets/3f013c5f-fb12-4938-807d-5f0c29ee001d" />
</p>

## 4.3. Implementación Nodos ROS2
## 4.4. Simulación

# 5. Uso de Cámara
## 5.1. Monocular
## 5.2. Estéreo

# 6. ORB-SLAM

# 7. Mapa de Profundidad
## 7.1. Mapa de Profundidad
## 7.2. Nube de Puntos
## 7.3. Protocolo Anti-Huecos

# 8. Tratamiento Nube de Puntos

# 9. MultiDron
## 9.1. Generación
## 9.2. Mapa Conjunto

# 10. Implementación Real
## 10.1. Componentes
## 10.2. Protocolo Anti-Huecos
## 10.3. MultiDron