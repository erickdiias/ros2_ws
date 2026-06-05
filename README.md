# Robô Navegador — Trabalho ROS 2 + Stage

## Descrição

Nodo ROS 2 que controla um robô diferencial em simulação (Stage), guiando-o da posição inicial **(x = −7, y = −7)** até os alvos:

- **Alvo 1:** (x = 7, y = 7)
- **Alvo 2:** (x = 7, y = −3)

A navegação é feita por meio de uma sequência de waypoints intermediários, evitando colisões com os obstáculos do cenário. O controle utiliza odometria (`/odom`) e publica velocidades em `/cmd_vel`.

---

## Pré-requisitos

- ROS 2 (Humble ou superior)
- Pacote `stage_ros2`: [https://github.com/tuw-robotics/stage_ros2](https://github.com/tuw-robotics/stage_ros2)
- Arquivos de mundo e launch substituídos conforme orientação do enunciado (`new_cave.world` e `stage.launch.py`)
- Python 3.8+

---

## Estrutura do Pacote

```
my_py_pkg/
├── my_py_pkg/
│   └── waypoint_follower.py   # Nodo principal de navegação
├── resource/
├── package.xml
├── setup.cfg
└── setup.py
```

---

## Como Executar

### 1. Compile o workspace

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

### 2. Inicie a simulação Stage com o cenário da tarefa

```bash
ros2 launch stage_ros2 stage.launch.py world:=new_cave \
    enforce_prefixes:=false one_tf_tree:=true
```

### 3. Em outro terminal, execute o nodo de navegação

```bash
source ~/ros2_ws/install/setup.bash
ros2 run my_py_pkg robot_controller
```

---

## Funcionamento

O nodo implementa uma máquina de estados simples por waypoint:

| Estado | Comportamento |
|---|---|
| `orienting` | Rotaciona no lugar até apontar para o próximo waypoint |
| `moving` | Avança em linha reta com correção angular |

A posição é lida do tópico `/odom` com offset `(−7, −7)` para corrigir a origem da odometria do Stage. O yaw é extraído do quaternion via conversão para ângulo de Euler.

A sequência de waypoints foi definida manualmente para contornar os obstáculos do mapa `new_cave`:

```
(-2, -7) → (-2, 4) → (7.5, 4.5) → (7.8, 7.8) → ...
→ (2, 7) → (2, 3) → (-2, 3) → (-2, -3) → (8, -3)
```

---

## Tópicos ROS 2 Utilizados

| Tópico | Tipo | Papel |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | Leitura de posição e orientação |
| `/cmd_vel` | `geometry_msgs/Twist` | Envio de velocidades linear e angular |

---

## Vídeo de Demonstração

🎥 Link: _\<[inserir link do YouTube aqui](https://youtu.be/Qyi_tCfmu68)\>_

---

## Autores

Desenvolvido como parte da disciplina de **Tópicos em Sistemas Robóticos e Introdução à Robótica Inteligente**.
