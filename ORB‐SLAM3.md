# Índice
- [1. Instalación](#1-Instalación)

# 1. Instalación
- Compila ORB-SLAM3 "core"

```bash
cd ~
git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git
cd ORB_SLAM3
chmod +x build.sh
./build.sh  # si falla por C++11, cambia a C++14 y reintenta
```

(Algunas guías recientes recomiendan forzar C++14 antes de ```build.sh``` en sistemas modernos.)