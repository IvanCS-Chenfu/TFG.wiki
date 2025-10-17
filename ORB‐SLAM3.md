# Índice
- [1. Instalación](#1-Instalación)

# 1. Instalación
- Instala Dependencias

[Pulsa Aquí](https://github.com/bharath5673/ORB-SLAM3?tab=readme-ov-file)

[ROS2](https://github.com/zang09/ORB_SLAM3_ROS2)

```bash
sudo apt update
sudo apt install -y libeigen3-dev
# Pangolin (recomendado por los autores del paquete)
cd ~/Documents
git clone https://github.com/stevenlovegrove/Pangolin.git
cd Pangolin
./scripts/install_prerequisites.sh recommended
cmake -B build && cmake --build build -j$(nproc)
sudo cmake --install build

# Asegura que /usr/local/lib esté en tu LD_LIBRARY_PATH
grep -q '/usr/local/lib' ~/.bashrc || echo 'export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH' >> ~/.bashrc
source ~/.bashrc
# OpenCV: en Ubuntu 22.04 ya viene 4.5.x desde python3-opencv/libopencv-dev
python3 -c "import cv2; print(cv2.__version__)"  # debería ser >=4.2
```

- Compila ORB-SLAM3 "core"

```bash
cd ~
git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git
cd ORB_SLAM3
sed -i 's/-std=c++11/-std=c++14/g' CMakeLists.txt
grep -R --line-number "\-std=c\+\+11" .
chmod +x build.sh
./build.sh  # si falla por C++11, cambia a C++14 y reintenta
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=14
make -j$(nproc)
```

(Algunas guías recientes recomiendan forzar C++14 antes de ```build.sh``` en sistemas modernos.)

- Dependencias ROS

```bash
cd
sudo apt install -y ros-iron-vision-opencv ros-iron-message-filters libeigen3-dev
# Pangolin (igual que arriba)
```

- Incluir el wrapper en tu Workspace

```bash
cd ~/my_ws/src
git clone https://github.com/zang09/ORB_SLAM3_ROS2.git orbslam3_ros2
cd ..
sudo apt update
sudo apt install -y \
  python3-ament-package \
  ros-iron-ament-cmake \
  python3-colcon-common-extensions
colcon build
```