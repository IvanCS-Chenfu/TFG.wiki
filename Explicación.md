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

- [5. ORB-SLAM](#6-ORB-SLAM)
   - [5.1. Instalación](#51-Instalación)

- [6. Nube de Puntos](#7-Nube-de-Puntos)
   - [6.1. Mapa de Profundidad](#71-Mapa-de-Profundidad)
   - [6.2. Nube de Puntos](#72-Nube-de-Puntos)
   - [6.3. Protocolo Anti-Huecos](#73-Protocolo-Anti-Huecos)

- [7. Tratamiento Nube de Puntos](#8-Tratamiento-Nube-de-Puntos)

- [8. MultiDron](#9-MultiDron)
   - [8.1. Generación](#91-Generación)
   - [8.2. Mapa Conjunto](#92-Mapa-Conjunto)

- [9. Implementación Real](#10-Implementación-Real)
   - [9.1. Componentes](#101-Componentes)
   - [9.2. Protocolo Anti-Huecos](#102-Protocolo-Anti-Huecos)
   - [9.3. MultiDron](103-MultiDron)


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
En cuanto a los actuadores utilizados para el dron, tenemos los motores. Según el parámetro ```fisico_brazos_numero``` tendremos más o menos "Links" sobre los que realizar una fuerza y un torque (actuaciones que realizaría un motor). [Bibliografía](https://github.com/IvanCS-Chenfu/Gazebo/wiki/Actuadores-y-Sensores#21-Links).

Debido a eso, en nuestro [archivo. xacro](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/urdf/dron_plugins.xacro), dentro de las macros ```<xacro:if ...>```, introduciremos un plugin de gazebo con tantos tópicos como motores ("Links" sobre los que actuar) tengamos.

```xacro
<xacro:if value="${fisico_brazos_numero == 6}">
    <!-- Crear Brazos -->
    <xacro:brazo_total name="arriba_izquierda" yaw="${fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="izquierda" yaw="${pi/2}"/>
    <xacro:brazo_total name="abajo_izquierda" yaw="${pi - fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="abajo_derecha" yaw="${pi + fisico_brazos_grados/180*pi}"/>
    <xacro:brazo_total name="derecha" yaw="${-pi/2}"/>
    <xacro:brazo_total name="arriba_derecha" yaw="${- fisico_brazos_grados/180*pi}"/>

    <!-- Plugin Motores -->
    <gazebo> 
        <plugin name="plugin_actuar_motores" filename="libplugin_actuar_motores.so">
            <motor1>arriba_izquierda_motor</motor1>
            <topic1>motor/arr_iz</topic1>

            <motor2>izquierda_motor</motor2>
            <topic2>motor/iz</topic2>

            <motor3>abajo_izquierda_motor</motor3>
            <topic3>motor/ab_iz</topic3>

            <motor4>abajo_derecha_motor</motor4>
            <topic4>motor/ab_der</topic4>

            <motor5>derecha_motor</motor5>
            <topic5>motor/der</topic5>

            <motor6>arriba_derecha_motor</motor6>
            <topic6>motor/arr_der</topic6>

            <fuerza2torque>${actuadores_conversor_fuerza2torque}</fuerza2torque>
        </plugin>
    </gazebo>
</xacro:if>
```

Este "tag" llama al [plugin "Actuar Motores"](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/plugins/plugin_actuar_motores.cpp) el cual realiza lo siguiente:
- Se suscribe a los tópicos dados por el archivo ```.xacro```. 
```cpp
// Crear suscripción a cada tópico
subs_[i] = ros_node_->create_subscription<std_msgs::msg::Float64>
(topic_names_[i], 10, [this, i](const std_msgs::msg::Float64::SharedPtr msg)
{
    this->OnWrench(i, msg);
});
```
- Obtiene la fuerza del tópico suscrito. El torque es proporcional a la fuerza realizada. Cáda hélice gira en el sentido para evitar que el dron rote sobre su eje {z} por tercera ley de newton (en la imagen siguiente cada color representa una dirección de giro).
```cpp
void OnWrench(int idx, const std_msgs::msg::Float64::SharedPtr msg) 
{
last_forces_[idx]  = {0, 0, msg->data};
last_torques_[idx] = {0, 0, msg->data*fuerza2torque};

if (idx%2 == 0)
{
    last_torques_[idx] = -last_torques_[idx];
}
}
```
<p align="center">
   <img height="300" alt="ChatGPT Image 3 feb 2026, 09_55_16" src="https://github.com/user-attachments/assets/4165ffbf-41e4-4ea2-bcfd-5fb6ba0f0b43"/>
</p>

- Finalmente, el plugin aplica la fuerza en los motores ("Links") elegidos por el tópico donde se ha publicado. En la imagen se muestran los tópicos para un dron de 4 hélices.
```cpp
void OnUpdate() 
{
  for (int i = 0; i < numero_motores; ++i)
  {
    if (links_[i])
    {
      links_[i]->AddRelativeForce(last_forces_[i]);     // Sobre el centro de masas
      links_[i]->AddRelativeTorque(last_torques_[i]);   // Sobre el centro de masas
    }
  }
}
```
<p align="center">
   <img width="144" height="73" alt="image" src="https://github.com/user-attachments/assets/ff8e1567-ef41-4b75-8da1-99b2d982b43d" />
</p>


## 3.2. Ground Truth
Con el fin de construir un buen control del dron, se obtienen los valores de "Pose", "Velocidad" y "Aceleración" real del drón (Ground Truth). [Bibliografía](https://github.com/IvanCS-Chenfu/Gazebo/wiki/Actuadores-y-Sensores#31-Links).

Para ello, en nuestro [archivo. xacro](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/urdf/dron_plugins.xacro), introduciremos un plugin de gazebo con un tópico para cada variable a obtener.

```xacro
<gazebo> 
    <plugin name="plugin_sensor_groundtrurh" filename="libplugin_sensor_groundtrurh.so">
        <link_name>cuerpo</link_name>

        <topic_pose>sensor/GT/pose</topic_pose>
        <topic_vel>sensor/GT/vel</topic_vel>
        <topic_acc>sensor/GT/acc</topic_acc>

        <publish_rate>${sensores_ground_truth_publish_rate}</publish_rate>
        <frame_id>world</frame_id>
        <frame_propio>false</frame_propio>
    </plugin>
</gazebo>
```

Este "tag" llama al [plugin "Sensor GroundTruth"](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/plugins/plugin_sensor_groundtrurh.cpp) el cual realiza lo siguiente:
- Publica en los tópicos dados por el archivo ```.xacro```. 
```cpp
pub_pose_ = ros_node_->create_publisher<geometry_msgs::msg::PoseStamped>(topic_pose_name_, 10);
pub_vel_ = ros_node_->create_publisher<geometry_msgs::msg::TwistStamped>(topic_vel_name_, 10);
pub_acc_ = ros_node_->create_publisher<geometry_msgs::msg::AccelStamped>(topic_acc_name_, 10);
```
- Obtiene la pose, la velocidad y la aceleración (mediante derivación) del dron.
```cpp
const auto pose = link_->WorldPose();

auto v_lin = link_->WorldLinearVel();
auto v_ang = link_->WorldAngularVel();

const double dt = (sim_time - prev_time_).Double();

ignition::math::Vector3d a_lin = (v_lin - prev_v_lin_) / dt;
ignition::math::Vector3d a_ang = (v_ang - prev_v_ang_) / dt;
```

- Finalmente, el plugin publica los valores en los tópicos correspondientes. En la imagen se muestran los tópicos de los cuales se obtienen el "Ground Truth".
```cpp
pub_pose_->publish(msg_pose);
pub_vel_->publish(msg_vel);
pub_acc_->publish(msg_acc);
```
<p align="center">
   <img width="149" height="57" alt="image" src="https://github.com/user-attachments/assets/b8316934-27b8-4f6f-b76f-5ebfdafb251f" />
</p>

## 3.3. Sensores
### 3.3.1. Cámara
El principal sensor de este proyecto es la cámara.
En el [archivo .xacro](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/plugins/plugin_actuar_motores.cpp) se utilizarán los siguientes parámetros para el uso de la cámara.

```xacro
<xacro:arg name="sensores_camara_porcentaje_estereo" default= "0.3"/>
<xacro:arg name="sensores_camara_publish_rate" default= "30.0"/>
<xacro:arg name="sensores_camara_mostrar_gazebo" default= "false"/>
```

El parámetro ```sensores_camara_porcentaje_estereo``` será el más importante ya que muestra donde se situaran las cámaras en caso de estéreo. Si dicho parámetro es ```1.0``` se pondrán las dos cámaras (dos cuadrados amarillos en la imagen) a los extremos del dron. Sin embargo, si el parámetro es ```0.0``` el dron solo tendrá una cámara (no estéreo) la cual se encontrará en el centro.

<p align="center">
   <img height="120" alt="image" src="https://github.com/user-attachments/assets/52c05441-6334-49f3-8458-9fba558185f0" />
   <img height="120" alt="image" src="https://github.com/user-attachments/assets/0d09330b-f15a-4ea5-9ca9-736255004c27" />
</p>

Los valores intermedios serán distintas posiciones de las dos cámaras (estéreo) sobre la cabeza del dron.

En el archivo ```.xacro``` se crearán macros que construirán los "Links" necesarios (cámaras) y sus "Joints" (para juntarlas con el cuerpo del dron). Finalmente se utilizarán esas macros de la siguiente manera (dependiendo de si es estéreo o mono):

```xml
<xacro:if value="${sensores_camara_porcentaje_estereo == 0.0}">
    <xacro:link_camara name="mono"/>
    <xacro:joint_camara_mono name="mono"/>
</xacro:if>
<xacro:unless value="${sensores_camara_porcentaje_estereo == 0.0}">
    <xacro:link_camara name="izq"/>
    <xacro:joint_camara_estereo name="izq" izquierda="1.0"/>
    <xacro:link_camara name="der"/>
    <xacro:joint_camara_estereo name="der" izquierda="1.0"/>
</xacro:unless>
```

# 4. Control Trayectoria del Dron
## 4.1. Generar la Trayectoria
Para generar las trayectorias se han utilizado Acciones de ROS2 ([Bibliografía](https://github.com/IvanCS-Chenfu/ROS2/wiki/Acciones)). El usuario introducirá un "Goal" al servidor de la acción (posición a la que ir en el tiempo deseado) y la accción publicará en su tópico ```/feedback``` la trayectoria a seguir en cada instante de tiempo.

La interfaz de la acción a usar es [TrayAction.action](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/action/TrayAction.action)
```action
# entrada
geometry_msgs/PoseStamped target_pose
float32 tx
float32 ty
float32 tz
float32 tyaw
---
# salida
bool success
float32 t_total
---
# Feedback
float32 t_act
# Para cada eje: [pos, vel, acc, jerk, ratio]  (5 elementos)
std_msgs/Float64MultiArray x
std_msgs/Float64MultiArray y
std_msgs/Float64MultiArray z
std_msgs/Float64MultiArray yaw
```

Se eligirá la trayectoria utilizando el parámetro ```control.tray.usar_veltrap: 'false'``` del archivo [tray_dron.yaml](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/config/tray_dron.yaml).

Esto activará en el launch [generar_dron](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/launch/generar_dron.launch.py) una acción u otra.

### 4.1.1. Polinomio Cúbico
Para seguir una trayectoria de polinomio cúbico, la trayectoria deberá tener la siguiente forma:

$$
x = a_0 + a_1*t + a_2*t^2 + a_3*t^3
$$

$$
v = a_1 + 2*a_2*t + 3*a_3*t^2
$$

$$
a = 2*a_2 + 6*a_3*t
$$

$$
j = 6*a_3
$$

Cada coeficiente dependerá de las posiciones y velocidades (tanto iniciales como finales) y del tiempo que tarde en llegar a la posición final.

$$
a_0 = q0
$$

$$
a_1 = v0
$$

$$
a_2 = \frac{3*(qf-q0) - (2*v0 + vf)*tf}{tf^2}
$$

$$
a_3 = \frac{2*(q0-qf) - (v0 + vf)*tf}{tf^3}
$$

Esto se calculará para cada variable ("x", "y", "z", y "yaw"). Debido a eso se utilizará en la acción [gen_tray_punto.cpp](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/control_tray/gen_tray_punto.cpp) la estructura siguiente:
```cpp
struct coef_cubic
{
    double a0;
    double a1;
    double a2;
    double a3;

    double tf;
};

coef_cubic calcular_coeficientes(double q0, double qf, double v0, double vf, double tf)
{
    coef_cubic c;
    c.tf = tf;
    c.a0 = q0;
    c.a1 = v0;
    c.a2 = (3.0*(qf - q0) - (2.0*v0 + vf)*tf) / (tf*tf);
    c.a3 = (2.0*(q0 - qf) + (v0 + vf)*tf) / (tf*tf*tf);

    return c;
}
```

Los valores de los coeficientes se evaluan en la función ```eval_cubic()```.

```cpp
std_msgs::msg::Float64MultiArray eval_cubic(const coef_cubic &c, double t)
{
    std_msgs::msg::Float64MultiArray msg;
    msg.data.resize(5);
    
    double tt  = t;
    double tt2 = t * t;
    double tt3 = t * t * t;

    if (c.tf > t)
    {
        tt  = t;
        tt2 = t * t;
        tt3 = t * t * t;
    }
    else
    {
        tt  = c.tf;
        tt2 = c.tf * c.tf;
        tt3 = c.tf * c.tf * c.tf;
    }

    msg.data[0]  = c.a0 + c.a1*tt + c.a2*tt2 + c.a3*tt3;
    msg.data[1]  = c.a1 + 2.0*c.a2*tt + 3.0*c.a3*tt2;
    msg.data[2]  = 2.0*c.a2 + 6.0*c.a3*tt;
    msg.data[3] = 6.0*c.a3;
    msg.data[4] = (tt / c.tf) * 100.0;

    return msg;
}
```

Finalmente se publica la trayectoria en el tópico ```/feedback```.
```cpp
t = (this->get_clock()->now() - t0).seconds();

std_msgs::msg::Float64MultiArray msg_x = eval_cubic(cx, t);
std_msgs::msg::Float64MultiArray msg_y = eval_cubic(cy, t);
std_msgs::msg::Float64MultiArray msg_z = eval_cubic(cz, t);
std_msgs::msg::Float64MultiArray msg_yaw = eval_cubic(cyaw, t);

feedback_msg->t_act = static_cast<float>(t);
feedback_msg->x   = msg_x;
feedback_msg->y   = msg_y;
feedback_msg->z   = msg_z;
feedback_msg->yaw = msg_yaw;

goal_handle->publish_feedback(feedback_msg); 
```

[Grabación de pantalla desde 03-02-26 10:30:41.webm](https://github.com/user-attachments/assets/b6c0f788-c9ea-4117-be9f-c79ace00f6a8)

### 4.1.2. Perfil Trapezoidal de Velocidades
Para seguir una trayectoria con un perfil de velocidades trapezoidal, la trayectoria deberá tener la siguiente forma:

<p align="center">
   <img width="301" height="295" alt="image" src="https://github.com/user-attachments/assets/506b4af5-303c-4e45-93be-07639d39bd88" />
</p>

- Primer Tramo:
$$
x = p_0 +  signo*(\abs{v_0}*t + 0.5*a*t^2)
$$

$$
v = signo*(\abs{v_0} + a*t)
$$

$$
a = signo*a
$$
- Segundo Tramo ($p_1$ es todo lo recorrido hasta ese momento):
$$
x = p_1 +  signo*(v_{max}*t)
$$

$$
v = signo*(v_{max})
$$

$$
a = 0
$$
- Tercer Tramo ($p_2$ es todo lo recorrido hasta ese momento):
$$
x = p_2 +  signo*(v_{max}*t - 0.5*a*t^2)
$$

$$
v = signo*(v_{max} - a*t)
$$

$$
a = -signo * a
$$

Los coeficientes a utilizar ahora son: aceleraciones, velocidad máxima, tiempos (para saber cuando pasar de tramo) y posiciones (iniciales de cada tramo). Estos coeficientes se calcularán para cada variable ("x", "y", "z", y "yaw"). Debido a eso se utilizará en la acción [gen_tray_veltrap.cpp](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/control_tray/gen_tray_veltrap.cpp) la estructura siguiente:
```cpp
struct trap_vel
{
    double p0, pf;
    double v0, vf;
    double tf;

    double a;
    double s;       // +1 o -1
    double v_max;   // pico

    double t1, tc, t2;  // duraciones
    double p1, p2;      // posiciones en cambios

    bool triangular;
};
```

En cuanto a la velocidad máxima en cada eje, se da un parámetro que dice el módulo de la velocidad máxima (lo más rapido que puede ir el dron en cualquier dirección). Los parámetros (velocidad máxima y tiempo de aceleración) a utilizar se encontrarán en el archivo [tray_dron.yaml](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/config/tray_dron.yaml).

Para pasar dicha velocidad a cada eje, se proyecta el valor sobre el vector $q_f - q_0$ utilizando la función ```proyección()```.

Una vez obtenida la velocidad máxima del eje, se calcula la aceleración querida en los tramos 1 y 3 en la función ```calcular_coeficientes()```.
```cpp
c.a = vmax/t_a;
```

Con esta, se calculará la distancia que se recorrería en los tramos 1 y 3. Si esta fuese mayor a la distancia que queremos recorrer, estaríamos hablando de un perfil de velocidades triangular.

- Perfil Triaungular
```cpp
double x1 = (vmax*vmax-v0*v0)/(2*c.a);
double x2 = (vmax*vmax-vf*vf)/(2*c.a);

if (x1 + x2 >= std::abs(qf - q0))     // Triangular
```

En este caso, puede que los puntos inicial y final estén tan cerca que la aceleración no llegue a la velocidad máxima. Debido a ello la nueva velocidad máxima será:
```cpp
c.v_max = std::sqrt(std::max(0.0, c.a*std::abs(qf - q0) + 0.5*(std::abs(v0)*std::abs(v0) + std::abs(vf)*std::abs(vf))));
```

Se calcularán finalmente los tiempos de las 2 fases (1 y 3) y las posiciones finales de cada fase (área bajo la curva de la velocidad).
```cpp
c.t1 = (c.v_max - std::abs(v0)) / c.a;
.t2 = (c.v_max - std::abs(vf)) / c.a;
c.tc = 0.0;

const double dx1 = 0.5*(std::abs(v0) + c.v_max)*c.t1;
c.p1 = q0 + c.s * dx1;
c.p2 = c.p1;
c.tf = c.t1 + c.t2; 
```

- Perfil Trapezoidal
```cpp
double x1 = (vmax*vmax-v0*v0)/(2*c.a);
double x2 = (vmax*vmax-vf*vf)/(2*c.a);

if (x1 + x2 >= std::abs(qf - q0))     // Triangular
/* Cuerpo Triangular*/
else                        // Trapezoidal
```

En este caso la velocidad máxima si será la calculada mediante proyección y se calculan tambié los tiempos y las posiciones de las 3 fases.
```cpp
c.v_max = vmax;

c.t1 = (c.v_max - std::abs(v0))/c.a;
c.tc = (std::abs(qf - q0) - x1 - x2) / c.v_max;
c.t2 = (c.v_max - std::abs(vf))/c.a;

const double dx1 = 0.5*(std::abs(v0) + c.v_max)*c.t1;
c.p1 = q0 + c.s * dx1;
c.p2 = c.p1 + c.s * (c.v_max * c.tc);
c.tf = c.t1 + c.tc + c.t2;
```

Los valores de los coeficientes se evaluan en la función ```eval_trap()```.

```cpp
if (tt <= c.t1)
{
    const double tau = tt;

    a    =  c.s * c.a;
    v    =  c.s * (std::abs(c.v0) + c.a*tau);
    p    =  c.p0 + c.s * (std::abs(c.v0)*tau + 0.5*c.a*tau*tau);
}
else if (tt <= c.t1 + c.tc)     // si es triangular -> c.tc = 0 -> no se da este caso
{
    const double tau = tt - c.t1;

    a    = 0.0;
    v    = c.s * c.v_max;
    p    = c.p1 + c.s * (c.v_max * tau);
}
else
{
    const double tau = tt - (c.t1 + c.tc);

    a    = -c.s * c.a;
    v    =  c.s * (c.v_max - c.a*tau);
    p    =  c.p2 + c.s * (c.v_max*tau - 0.5*c.a*tau*tau);
}
```

Finalmente se publica la trayectoria en el tópico ```/feedback```.
```cpp
t = (this->get_clock()->now() - t0).seconds();

std_msgs::msg::Float64MultiArray msg_x = eval_trap(cx, t);
std_msgs::msg::Float64MultiArray msg_y = eval_trap(cy, t);
std_msgs::msg::Float64MultiArray msg_z = eval_trap(cz, t);
std_msgs::msg::Float64MultiArray msg_yaw = eval_trap(cyaw, t);

feedback_msg->t_act = static_cast<float>(t);
feedback_msg->x   = msg_x;
feedback_msg->y   = msg_y;
feedback_msg->z   = msg_z;
feedback_msg->yaw = msg_yaw;

goal_handle->publish_feedback(feedback_msg); 
```

[Grabación de pantalla desde 03-02-26 11:21:36.webm](https://github.com/user-attachments/assets/f112da6d-6c67-41b6-878c-4e34d6e89603)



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
Para la implementación de las ecuaciones físicas en nodos de ROS2, se han utilizado varios parámetros del archivo [tray_dron.yaml](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/config/tray_dron.yaml).

```yaml
/**:
  ros__parameters:
    # !Cuidado con poner trayy xacro juntos: mismo nombre!
    fisico.cuerpo.masa: 1.4                                           # en kg (total del dron: brazos + motores + cuerpo)
    fisico.cuerpo.matriz_inercia: [1e-4, 1e-4, 1e-4, 0.0, 0.0, 0.0]   # [ixx, iyy izz, ixy, ixz, iyz] (total del dron: brazos + motores + cuerpo)

    fisico.brazos.longitud: 1.4               # en m (respecto al centro del cuerpo) 
    fisico.brazos.grados: 45.0                # grados respecto al frente 

    fisico.constante.gravedad: -9.81          # en m/s²

    
    control.fuerza.kp: 2.5
    control.fuerza.kv: 5.0

    control.torque.kr: 0.5
    control.torque.kw: 0.5
```

En el nodo [control_calcular_fuerzas](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/control_tray/control_calcular_fuerzas.cpp) se le pasarán estos parámetros y obtendrá la pose y la velocidad actual en cada instante de tiempo.

Por otro lado obtendrá la trayectoria utilizando el tópico ```/feedback``` de la acción.

Todo esto se pasará a matrices y vectores de la librería ```<eigen3/Eigen/Dense>``` para las operaciones matriciales y de vectores vistas anteriormente.

Los cálculos no se mencionarán aquí. Sin embargo, se pueden ver en la función ```enviar_fuerzas()``` del nodo nombrado.

A continuación, se calculará las fuerzas y los torques:
```cpp
Vector3d F_des = - (Kp * ep) - (Kv * ev) + m * (x_ddot_des - g);        // Desde World
F_des = R_act.transpose()*F_des;                                        // Desde Cuerpo

Vector3d tau_des = -Kr*er - Kw*ew + J*R_act.transpose()*R_des*Omega_dot_des+ w_b.cross(J*w_b);  // Desde Cuerpo
```

Finalmente se publicarán ambos valores para que el nodo [aplicar_fuerzas_dron](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/control_tray/aplicar_fuerzas_dron.cpp) calcule que fuerzas enviar a cada motor.
```cpp
std_msgs::msg::Float64 fuerza_deseada;
fuerza_deseada.data = F_des.z();
pub_fuerza_->publish(fuerza_deseada);

geometry_msgs::msg::Vector3Stamped torque_deseado;
torque_deseado.header.frame_id = "cuerpo";
torque_deseado.vector.x = tau_des.x();
torque_deseado.vector.y = tau_des.y();
torque_deseado.vector.z = tau_des.z();

pub_torque_->publish(torque_deseado);
```

### 4.3.1. Dron de 4 Brazos

Las fuerzas y torques ejercidos por cada motor, se relacionan con las fuerzas y torques sobre el sistema del dron de la siguiente manera:

$$
\begin{matrix}
T \\
\tau_x \\
\tau_y \\
\tau_z
\end{matrix}
=
\begin{matrix}
1 & 1 & 1 & 1 \\
l*sin(\theta) & l*sin(\pi - \theta) & l*sin(\pi + \theta) & l*sin(-\theta) \\
-l*cos(\theta) & -l*cos(\pi - \theta) & -l*cos(\pi + \theta) & -l*cos(-\theta) \\
-k & k & -k & k \\
\end{matrix}
*
\begin{matrix}
f_1 \\
f_2 \\
f_3 \\
f_4
\end{matrix}
$$

Debido a ello, el nodo [aplicar_fuerzas_dron](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/control_tray/aplicar_fuerzas_dron.cpp) obtendrá las fuerzas y torques sobre el sistema del dron y los multiplicará por la inversa de dicha matriz cuadrada.

```cpp
Eigen::Matrix4d A_{Eigen::Matrix4d::Zero()};

A_.setZero();
A_.row(0) << 1, 1, 1, 1;
A_(1,0) =  longitud_brazo*s1;
A_(1,1) =  longitud_brazo*s2;
A_(1,2) =  longitud_brazo*s3;
A_(1,3) =  longitud_brazo*s4;

A_(2,0) = -longitud_brazo*c1;
A_(2,1) = -longitud_brazo*c2;
A_(2,2) = -longitud_brazo*c3;
A_(2,3) = -longitud_brazo*c4;

A_(3,0) = -1.0*fuerza2torque;
A_(3,1) = 1.0*fuerza2torque;
A_(3,2) = -1.0*fuerza2torque;
A_(3,3) = 1.0*fuerza2torque;

Ainv_ = A_.inverse();

Eigen::Vector4d U;
U << fuerza_total, torque.x(), torque.y(), torque.z();

Eigen::Vector4d f = Ainv_ * U;
```

Estos valores obtenidos serán los que se publiquen en los tópicos del [plugin actuador](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/plugins/plugin_actuar_motores.cpp).

```cpp
msg.data = f[0];
pub_motor1->publish(msg);
msg.data = f[1];
pub_motor2->publish(msg);
msg.data = f[2];
pub_motor3->publish(msg);
msg.data = f[3];
pub_motor4->publish(msg);
```

## 4.4. Simulación

- Gráfica Error (pose "Ground Truth" vs pose Trayectoria) con Trayectoria Cúbica

https://github.com/user-attachments/assets/1dd70a0c-c1fa-4409-b77e-2f3e5fd6e7cb

- Gráfica Error (pose "Ground Truth" vs pose Trayectoria) con Trayectoria de Velocidad Trapezoidal

[Grabación de pantalla desde 03-02-26 12:14:55.webm](https://github.com/user-attachments/assets/12023cbe-c27c-4229-a133-fdaed8dd415a)

# 5. ORB-SLAM
## 5.1. Instalación
Para la instalación de ORB-SLAM se seguirá lo dicho en [este enlace](https://github.com/zang09/ORB_SLAM3_ROS2).

Una vez instalado ORB-SLAM y el bridge para ROS2, se crea un nuevo [archivo .launch](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/launch/orbslam_use.launch.py) para ejecutar los nuevos nodos dependiendo de si tenemos estéreo o mono.

Este launch se ejecutará en por el archivo [generar_dron.launch.py](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/launch/generar_dron.launch.py) si el parámetro ```orbslam.activar``` de [sim_dron.yaml](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/config/sim_dron.yaml) es "True".

```python
orbslam_launch_path = os.path.join (get_package_share_directory('mi_tfg'), 'launch', 'orbslam_use.launch.py')
...
default_activar_orbslam = str(params_sim.get('orbslam.activar', 'false'))
...
IncludeLaunchDescription(
     PythonLaunchDescriptionSource(orbslam_launch_path),
     condition=IfCondition(activar_orbslam)
     ),
```

Este nuevo launch también obtendrá ```orbslam.estereo``` del mismo ```.yaml``` el cual elegirá uno de los nodos (setereo o mono) a ejecutar.
```python
mono_node = Node(
                condition=UnlessCondition(usar_estereo), 
                package='orbslam3',
                executable='mono',
                name='orbslam3_mono',
                output='screen',
                arguments=[vocab, yaml_mono],
                parameters=[{'use_sim_time': use_sim_time}],
                remappings=[
                            ('camera', 'sensor/camara_mono/image_raw')
                            ],
                )

stereo_node = Node(
                condition=IfCondition(usar_estereo), 
                package='orbslam3',
                executable='stereo',
                name='orbslam3_stereo',
                output='screen',
                arguments=[vocab, yaml_stereo, rectify],
                parameters=[{'use_sim_time': use_sim_time}],
                remappings=[
                            ('camera/left',  'sensor/camara_izq/image_raw'),
                            ('camera/right', 'sensor/camara_der/image_raw')
                            ],
                )
```

Estos nodos remapean los tópicos de los drones para ser utilizados por ORB-SLAM.

- Mono

https://github.com/user-attachments/assets/39f8c145-0afc-44e0-8f17-22bf01dde190

- Estéreo

https://github.com/user-attachments/assets/b7d9d5eb-3a51-4fca-b12b-63ceab840aa4

# 6. Mapa de Profundidad
## 6.1. Mapa de Profundidad
## 6.2. Nube de Puntos
## 6.3. Protocolo Anti-Huecos

# 7. Tratamiento Nube de Puntos

# 8. MultiDron
## 8.1. Generación
Para generar varios drones se va a reutilizar el archivo [generar_dron.launch.py](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/launch/generar_dron.launch.py) (archivo ```.launch``` el cual genera un solo dron). Se creará un nuevo archivo ```.launch``` el cual llame al anterior "n" veces. Este archivo será [multi_dron.launch.py](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/launch/multi_dron.launch.py).

Este archivo ejecuta gazebo, obtiene el "Path" del primer "launch" y lo ejecuta "n" veces".
```python
ld = LaunchDescription()

ld.add_action(
                ExecuteProcess
                (
                    cmd=[
                        'gazebo',
                        '--verbose',
                        '-s', 'libgazebo_ros_factory.so'],
                    output='screen'
                )
            )
ld.add_action(
                Node(
                        package='mi_tfg',
                        executable='clock',
                        name='clock',
                    )
            )



for i in range(n):
    ld.add_action(
                    GroupAction
                    ([
                        PushRosNamespace(f'{namespace_base}_{i}'),
                        IncludeLaunchDescription(
                                                    PythonLaunchDescriptionSource(single_launch_path),
                                                    launch_arguments={'start_gazebo': 'false'}.items()      ## Enviar al launch "generar_dron" para que no abra gazebo n veces
                                                ),
                    ])
                )
    
return ld
```

Para saber cuantos drones lanzar, utiliza el archivo [sim_dron.yaml](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/config/sim_dron.yaml) el cual es utilizado tambien por el [nodo generador](https://github.com/IvanCS-Chenfu/TFG/blob/main/mi_TFG/src/generar_URDF/generador_URDF.cpp) para crear un cuadrado en el que aparecerán los drones de manera aleatoria.
```yaml
/**:
  ros__parameters:
    dron.numero: 4
    dron.namespace_base: "dron" 
    dron.spawn_box: [-5.0, 5.0, -5.0, 5.0] # [x1, x2, y1, y2] en metros
```

También es necesario poner un ```/namespace``` por dron para no solapar tópicos ni nodos. Todos los tópicos utilizados hasta ahora son relativos (no tienen ```/``` delante) por lo que se puede poner perfectamente un ```/namespace```.

<p align="center">
   <img width="335" height="366" alt="image" src="https://github.com/user-attachments/assets/c1ea9835-7d4a-4fe8-8b85-b1778aa662b1" />
   <img width="265" height="651" alt="image" src="https://github.com/user-attachments/assets/9665c0f2-89f5-4583-8977-74765506849f" />
</p>

Se puede comprobar en el siguiente video como funcionan perfectamente los drones conjuntos.

[Grabación de pantalla desde 03-02-26 12:35:10.webm](https://github.com/user-attachments/assets/d8a57e8c-db9c-42b2-8557-7fce2a3411ab)

## 8.2. Mapa Conjunto

# 9. Implementación Real
## 9.1. Componentes
## 9.2. Protocolo Anti-Huecos
## 9.3. MultiDron