# Localizador de EasyNav: del UKF de `fusion` a pasar la odometría tal cual (2026-12-01)

**Contexto.** En N2 (2026-11-30) todos los objetivos acababan bien en el marco `map` (≤ 0.24 m, ≤ 6°), pero en las vueltas de 180° el robot quedaba 15-22° mal orientado según FAST-LIO. El localizador era el `FusionLocalizer` de EasyNav (un UKF de robot_localization) alimentado solo con las velocidades de `/odom`.

## Qué pasaba

- **La entrada está bien.** Integrar la velocidad angular de `/odom` da el mismo yaw que su pose: 1-3° de diferencia en 1000-2000° girados (bags `2026-11-30_10-41..10-52_nav`).
- **El filtro va retrasado.** Un UKF suaviza la velocidad que estima, y la posición sale de integrar esa velocidad. Al empezar o acabar un giro, el yaw del filtro se queda atrás: `robot_pose` iba **~0.17 s por detrás** de FAST-LIO, con un error de yaw p95 de 10° y máximo de 15°. EasyNav daba la vuelta por terminada mientras el robot real aún no había girado del todo.
- **El reloj del robot lo empeora.** Los stamps de `/utlidar/cloud` y `/utlidar/imu` (y por tanto los de `/odom` y `/scan`) son del reloj del robot, no del de la NX: van de −0.18 a +4.5 s de desfase según la sesión, y derivan hasta ±86 ms/min dentro de un mismo bag. FAST-LIO no lo nota (nube e IMU comparten reloj), pero el filtro tiene que extrapolar hasta la hora de la NX. Con los stamps corregidos, el error del UKF baja a la mitad.
- **La TF `map->odom` engaña.** El UKF la calcula como su pose por la última TF `odom->base` que tenga, de otro instante. Por eso parecía ir *por delante* en los giros. La medida buena es comparar `robot_pose` con `/odom` en el mismo stamp.
- **EasyNav no trae un localizador que copie la odometría.** Se revisaron nuestra versión y la última de upstream (rolling, 93 commits más): `DummyLocalizer` pone `map->odom` identidad pero no escribe `robot_pose`; el resto son AMCL (contra un mapa) o `fusion`.

## Replay

`scripts/validation/replay_localizer.sh <bag> <params> [--restamp]` reproduce un bag de navegación en el contenedor contra EasyNav (con sim time, en otro dominio DDS y solo localhost, para que no pueda mover el robot), sin el `map->odom` que se grabó, y mide el localizador con `localizer_lag.py`. Con la configuración del robot da lo mismo que el robot (−128 ms en `map->odom`), así que sirve para comparar configuraciones.

Bag `2026-11-30_10-41-24_nav` (108 s, 1700° girados). Error de yaw de `robot_pose` frente a `/odom` en el mismo stamp:

| localizador | p95 | final | retraso |
|---|---|---|---|
| `fusion`, solo velocidades (el del robot) | 10.2° | −1.6° | +172 ms |
| ídem, stamps con la hora de la NX (`--restamp`) | 4.9° | −1.3° | −120 ms |
| ídem, ruido de proceso de vx, vy, vyaw = 1.0 | 25.3° | −9.2° | +297 ms |
| ídem + `--restamp` | 10.2° | +7.9° | +14 ms |
| `odom0` con la pose en modo `differential` | 11.5° | +5.6° | +260 ms |
| `sensor_timeout: 0.5` | no mejora | | |
| **`go2w_odom_localizer` (pasar `/odom`)** | **0.0°** | **0.0°** | **0 ms** |

Subir el ruido de proceso cambia retraso por deriva, pero ningún ajuste del UKF llega a cero: con una sola fuente, el filtro no tiene nada que mezclar y solo puede suavizar, es decir, retrasar.

## ¿Y un EKF bien configurado?

El `fusion` de arriba no era la configuración estándar de robot_localization. Para comparar en serio se probó también **el EKF tal como se recomienda para una odometría**: filtro en el marco `odom` (`world_frame: odom`, sin `map->odom` propio, así que no hay bucle) con la pose de FAST-LIO como medida absoluta (x, y, yaw) más su velocidad. Se probó además su **mejor caso**: covarianza realista en `/odom` (σ 2 cm y 0.5°, el temblor de L1; el driver publica 0.01, es decir σ 10 cm y 5.7°) y stamps con la hora de la NX.

Para que la comparación sea justa hay dos medidas:
- **en el stamp**: `robot_pose` frente a FAST-LIO en el instante que dice su stamp;
- **en el momento de uso**: `robot_pose` frente a dónde está el robot según FAST-LIO cuando EasyNav lo recibe. Esta no penaliza que el EKF prediga hacia delante, y sí que el passthrough entregue una pose de hasta un scan de antigüedad (65 ms). Solo es válida con `--restamp`.

| localizador (bag 10-41-24) | p95 en el stamp | p95 en el momento de uso | máx. | final |
|---|---|---|---|---|
| EKF en `odom`, covarianza del driver, reloj del robot | 14.0° | — | 20.7° | −6.2° |
| EKF en `odom`, covarianza realista, hora de la NX (mejor caso) | 5.1° | 5.4° | 9.0° | −1.5° |
| **passthrough**, mismas entradas | 0.0° | **0.4°** | 0.8° | 0.0° |

**Por qué el EKF no puede ganar aquí:**
1. **No hay información nueva que mezclar.** FAST-LIO ya es un filtro de Kalman iterado que fusiona la IMU del L1 y la nube. Pasar su salida por otro filtro es filtrar dos veces lo mismo. Además, sus errores de una muestra a otra están correlacionados, y el EKF los trata como independientes.
2. **Con una sola fuente, el EKF óptimo es la propia medida.** Si se le da a FAST-LIO la confianza que merece, la ganancia de Kalman tiende a 1 y la salida tiende a la entrada. Si se le da menos, suaviza, y suavizar es retrasar. Lo único que puede aportar es extrapolar entre scans, y eso, medido en el momento de uso, solo le quedaría 0.4° al passthrough.
3. **Más piezas que pueden fallar.** Covarianzas, ruido de proceso, stamps, frecuencias y la TF `map->odom` calculada mezclando instantes: cada una ha dado un problema distinto en estas pruebas.

**Cuándo sí haría falta un EKF:** cuando haya una fuente **independiente** de FAST-LIO que aporte algo:
- **GPS para navegar en coordenadas geográficas.** El montaje estándar es un filtro en `map` con GPS más la odometría como velocidad. Es para lo que está hecho `fusion`.
- **Si L5 muestra que FAST-LIO degenera en exterior.** Entonces las ruedas o la IMU del cuerpo podrían cubrir esos tramos. La odometría de ruedas del driver (velocidad de los motores y yaw de la IMU del cuerpo) no se ha medido; en un skid-steer patina en los giros.

Mientras tanto, lo correcto con las fuentes que tiene hoy el robot es pasar FAST-LIO tal cual. El plugin no cierra la puerta a lo otro: `fusion` sigue configurado y se vuelve a él cambiando `localizer_types`.

## Cambio

Paquete `src/go2w_odom_localizer`, plugin `go2w_odom_localizer/OdomLocalizer`:
- `robot_pose` = `map->odom` · pose plana de `/odom` (x, y, yaw, en `base_footprint`), con el mismo stamp y la velocidad de `/odom`.
- `map->odom` fijo: identidad por defecto (`map` = donde arrancó FAST-LIO, como ya suponía el NavMap plano), o `map_to_odom.{x,y,yaw}`. Un `/initialpose` en `map` lo recoloca.
- También publica `robot_pose` en `/localizer_node/odom/robot_pose`, para RViz y bags.

`config/easynav_real.params.yaml` usa `localizer_types: [odom]`. El bloque de `fusion` sigue ahí por si se quiere comparar (`[fusion]`).

## Pendiente

- Probarlo en lazo cerrado: Gazebo y luego repetir N2 en el robot (en la NX: `colcon build --symlink-install --packages-select go2w_odom_localizer`).
- El desfase de reloj sigue afectando a todo lo que mezcle stamps del L1 con la hora de la NX (TF, `/scan`). Arreglo propuesto: estimar el desfase en `go2w_driver` y corregir los stamps.
