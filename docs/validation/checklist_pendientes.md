# Sesión de pruebas pendientes (checklist)

Lo que falta para cerrar la validación y abrir el PR `test/validation` → `main`. Protocolo y criterios en [README.md](README.md). Cada prueba se graba con `record.sh` y al final pide la medida de cinta; **en las notas poner siempre el ID (N2, L5…), el lugar y el suelo**.

| Falta | Por qué |
|---|---|
| N1 2 min | el del 26/11 duró 40 s |
| N2 ×3 de cada (2, 5, 10 m) | probar la tolerancia de meta 0.1 rad / 0.2 m (`269cf82`) y el arreglo de la estela (`be7ffa2`) |
| N3 ×3 | solo se hizo 1 |
| N4, N5 | sin hacer |
| L3 giro izquierda + derecha | falta el giro a la derecha; al izquierdo le faltó la distancia entre marcas |
| L4 2º circuito | solo hay 1 |
| L5 exterior ×2 | sin hacer |

## Llevar

- Metro + cinta de carrocero (marcas en el suelo) + rotulador
- Plomada o algo para bajar en vertical desde el frontal de la cabeza
- Caja de cartón (~40 cm) para N3
- Una segunda persona (N4, y para mover el mando/apuntar)
- Batería cargada (y la de repuesto si está)
- PC con RViz en el WiFi del robot (`unitree26`)

## 0. Antes de empezar (NX)

```bash
cd ~/go2w_provisional
git status                      # tiene que estar limpio y en test/validation
git pull                        # sin internet: scripts/nx_internet.sh (ver README principal)
git log -1 --oneline            # 269cf82 o posterior
colcon build --symlink-install --packages-select go2w_bringup go2w_odom_localizer
```

Encender, y mientras el L1 se calienta (~30 min antes de L3/L4/L5) hacer primero EasyNav, que no necesita precisión de escala.

```bash
# T1: robot + FAST-LIO + lio_scan (robot QUIETO ~2 s al arrancar)
GO2_IFACE=enP8p1s0 source scripts/env.sh
ros2 launch go2w_bringup go2w.launch.py lio:=true 2>&1 | tee ~/launch.log
# T2: de pie
ros2 service call /mode go2_interfaces/srv/Mode "mode: 'stand_up'"
# T3: EasyNav
ros2 run easynav_system system_main --ros-args --params-file config/easynav_real.params.yaml
# PC: RViz con src/go2w_gazebo/rviz/go2w_sim.rviz, Fixed Frame map
```

Mensajes normales al arrancar EasyNav: `Failed to set Real Time`, `No data yet from: lidar` (una vez), `"map" does not exist` (solo al principio).

## 1. EasyNav (interior, robot recién encendido vale)

Usar `--no-raw` en todas: el bag con la nube cruda gasta ~40 % de un núcleo de la NX.

- [ ] **N1** — `scripts/validation/record.sh free --no-raw`, **2 min** quieto. En RViz: nada bajo el robot; una persona a 1, 2 y 3 m aparece en el NavMap (hacer captura).
- [ ] **N2** — un bag por tanda: `record.sh nav --no-raw` en T4 y en T5:
  ```bash
  for i in 1 2 3; do scripts/validation/send_goal.py 2 --back; done   # nota: N2 2m
  for i in 1 2 3; do scripts/validation/send_goal.py 5 --back; done   # nota: N2 5m
  for i in 1 2 3; do scripts/validation/send_goal.py 10 --back; done  # nota: N2 10m
  ```
  Mirar al final de cada vuelta: **orientación ≤ ~6°** y que no oscile al girar. Si oscila (gira a un lado y a otro sin parar), parar y avisar: se sube `angle_tolerance` a 0.15.
- [ ] **N3** — caja a 2.5 m en la ruta, `record.sh nav --no-raw` y `for i in 1 2 3; do scripts/validation/send_goal.py 5 --back; done` (nota: N3). Que la rodee sin tocarla las 3 veces.
- [ ] **N4** — `record.sh nav --no-raw` + `send_goal.py 5`; una persona se cruza a ~2 m delante del robot a mitad de camino (nota: N4). ×2: una vez cruzando, otra quedándose parada en la ruta unos segundos.
- [ ] **N5** — `record.sh nav --no-raw` y 10 min seguidos (nota: N5):
  ```bash
  for i in $(seq 10); do scripts/validation/send_goal.py 5 --back; done
  ```

## 2. FAST-LIO interior (con ≥ 30 min encendido)

EasyNav parado (Ctrl+C en T3) para que no mande `/cmd_vel`. Sin `--no-raw`: estos bags se quieren poder reproducir.

- [ ] **L3 izquierda** — marcar en el suelo el punto bajo el LiDAR (delante, plomada) y el de la parte trasera del cuerpo. `record.sh spin` y en otra terminal `scripts/validation/drive_line.py --spin 3`. Sin tocar el mando. Al final contesta: vueltas, desvío del punto delantero y trasero respecto a su marca (+ izquierda) y **distancia entre las dos marcas** (la que faltó).
- [ ] **L3 derecha** — igual con `drive_line.py --spin -3`.
- [ ] **L4 circuito 2** — marca de salida en el suelo, `record.sh loop`, circuito cerrado de 30-50 m con el mando, parar lo más cerca posible de la marca. Metro robot → marca.

## 3. Exterior (campo del MIC)

Solo FAST-LIO (sin EasyNav). Arrancar T1/T2 allí y dejar el robot quieto ~2 s al lanzar.

- [ ] **L5 circuito 1** — igual que L4: marca (cinta o una piedra), `record.sh loop`, 30-50 m, volver a la marca, metro robot → marca. Notas: tipo de suelo (hierba, tierra…), si hay paredes o árboles cerca.
- [ ] **L5 circuito 2** — otra vuelta, a ser posible por una zona con menos estructura (lejos de edificios): es donde FAST-LIO puede degenerar.

Si en RViz o en `/odom` se ve un salto o deriva grande, apuntar el momento en las notas: se documenta aunque falle.

## Al volver (PC)

```bash
F=2026-12-02   # fecha de la sesión
scp -r "unitree@192.168.123.18:go2w_provisional/bags/${F}_*" ~/go2w_ws/bags/
# contenedor (ws en /ws):
for b in bags/${F}_*/; do ros2 run go2w_metrics validate "$b"; done
```

Luego: informe de resultados en `results/` y PR `test/validation` → `main`.
