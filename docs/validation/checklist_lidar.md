# Sesión LiDAR para el paper (checklist)

Lo que falta de FAST-LIO para cerrar [`docs/paper/`](../paper/main.tex). Sin EasyNav. Protocolo y criterios en [README.md](README.md). **En las notas de `record.sh` poner siempre: ID (L2, L3, L4, L5), lugar, suelo, minutos desde el encendido y temperatura del L1.**

| Falta | Por qué |
|---|---|
| L3 giro izquierda ×2 | el del 30/11 no vale (se movió el robot con el bag grabando); al del 24/11 le faltó la distancia entre marcas |
| L3 giro derecha ×1 más | solo hay uno (1.2°/vuelta, en el límite) |
| L4 2º circuito | solo hay uno |
| L5 exterior ×2 | sin hacer |
| **L2 en frío + L2 en caliente** (recomendado) | ningún L2 tiene apuntado cuánto llevaba encendido el robot; es lo primero que preguntará un revisor tras el hallazgo del calentamiento. Comparar frío/caliente dice si el calentamiento explica parte del −3 % |
| Hora de encendido, temperatura del L1, lugar y suelo de **cada** prueba | el paper los necesita (Tabla II, "describe the sites"); los bags no los guardan |
| Estado del reloj de la NX | el paper tiene un TODO sobre la causa del desfase de los stamps del L1 (hasta 4.5 s) |
| Fotos | figura del robot y del montaje del L1, y de los sitios de prueba |
| (opcional) pared 1 m y ≥ 4.5 m, ×2 cada una | escala del L1 con más recorrido (ahora ±1 %) |

## Llevar

- Metro, cinta de carrocero (~12 m de línea para L2), rotulador, plomada
- **Termómetro de infrarrojos** (carcasa del L1, como en las pruebas de calentamiento)
- Móvil para fotos
- Batería cargada y una segunda persona para el mando
- Papel para apuntar horas y temperaturas (o `~/mediciones_<fecha>.txt` en la NX)

## 0. Antes de encender

Si se va a hacer L2 en frío: robot apagado desde la noche anterior (≥ 1 h), y la **línea de L2 ya pegada en el suelo** con marcas a 0, 5, 8, 10 y 12 m, para poder grabar nada más arrancar.

## 1. Arranque (NX)

```bash
cd ~/go2w_provisional && git status && git pull     # limpio, en test/validation
# T1: robot QUIETO ~2 s al arrancar
GO2_IFACE=enP8p1s0 source scripts/env.sh
ros2 launch go2w_bringup go2w.launch.py lio:=true 2>&1 | tee ~/launch.log
# T2
ros2 service call /mode go2_interfaces/srv/Mode "mode: 'stand_up'"
```

**Apuntar en cuanto arranque** (T3):

```bash
uptime -s                                   # hora de encendido (la NX arranca con el robot; está en UTC)
timedatectl; chronyc tracking 2>/dev/null   # ¿sincroniza la NX con NTP? Para el TODO del reloj
```

Apuntar también la temperatura del L1 (termómetro IR en la carcasa) y el % de batería.

Todos los bags **sin `--no-raw`**: hacen falta la nube y la IMU para reprocesar y para medir el reloj del robot. En cada `record.sh`, en las notas: `L3 izq 1, pasillo X, terrazo, +35 min, L1 24.5 C`.

## 2. L2 en frío (recomendado, nada más arrancar)

- [ ] **L2 frío**: en los primeros 5 min tras el encendido, `record.sh line` + `scripts/validation/drive_line.py 10` (0.3 m/s). Punto bajo el LiDAR sobre la marca 0, distancia a las dos marcas más cercanas al final. Notas: `L2 frio, +N min, L1 T C`.

Después, **esperar hasta tener ≥ 30 min encendido** antes de L3/L4 (se pueden preparar las marcas mientras tanto).

## 3. L3 giro (interior, ≥ 30 min encendido)

Antes de cada giro: marcar en el suelo el punto bajo el LiDAR (frontal de la cabeza, plomada) y el de la parte trasera del cuerpo, y **medir la distancia entre las dos marcas** (sin ella el giro no se puede puntuar).

- [ ] **L3 izquierda 1**: `record.sh spin` y en otra terminal `scripts/validation/drive_line.py --spin 3`.
- [ ] **L3 izquierda 2**: igual.
- [ ] **L3 derecha**: `drive_line.py --spin -3`.

**No tocar el robot hasta que `record.sh` termine y pida la medida.** Al final contesta: vueltas, desvío del punto delantero y del trasero respecto a su marca (+ izquierda, apuntar el lado de los dos) y distancia entre marcas.

## 4. L2 en caliente (recomendado)

- [ ] **L2 caliente**: igual que el frío, en la misma línea, con ≥ 30 min encendido. Notas: `L2 caliente, +N min, L1 T C`. Si da tiempo, una segunda pasada.

## 5. L4 circuito 2 (interior)

- [ ] Marca de salida en el suelo, `record.sh loop`, circuito cerrado de 30-55 m con el mando, parar lo más cerca posible de la marca. Metro robot → marca. Apuntar el recorrido y el tipo de sitio (pasillos, sala, columnas).

## 6. L5 exterior (campo del MIC)

Arrancar T1/T2 allí con el robot quieto, y esperar otra vez unos minutos si ha estado apagado (apuntar de nuevo `uptime -s` si se reinicia).

- [ ] **L5 circuito 1**: igual que L4 (marca de cinta o una piedra). Notas: suelo (hierba, tierra), paredes o árboles cerca.
- [ ] **L5 circuito 2**: por una zona con menos estructura, lejos de edificios: es donde FAST-LIO puede degenerar.
- [ ] Foto de cada recorrido (o marcarlo en un mapa) para describir el sitio en el paper.

Si en RViz se ve un salto o una deriva grande, apuntar el momento. Se documenta aunque falle.

## 7. (Opcional) Pared con más recorrido

Robot caliente, frente a una pared plana. `scripts/validation/wall_record.sh <metro>` a ~1 m y a ≥ 4.5 m, **recolocando el robot dos veces en cada distancia** (4 grabaciones).

## 8. Fotos para el paper

- [ ] Robot entero de lado, con fondo limpio.
- [ ] Primer plano del L1 en la cabeza (se ve el montaje boca abajo).
- [ ] Sitios de L2/L3/L4 con la cinta en el suelo.

## Al volver (PC)

```bash
F=2026-12-0X
scp -r "unitree@192.168.123.18:go2w_provisional/bags/${F}_*" ~/go2w_ws/bags/
# contenedor (ws en /ws):
for b in bags/${F}_*/; do ros2 run go2w_metrics validate "$b"; done
```

Pasar las notas (hora de encendido, temperaturas, batería, `chronyc`, lugares) a un fichero junto a los bags, para el informe en `results/` y para el paper.
