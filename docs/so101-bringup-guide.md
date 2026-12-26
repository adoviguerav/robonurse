# Guía de Bring-up Físico: SO-101 (Assembled Version) en macOS

Guía paso a paso para poner en marcha el **SO-101 ya ensamblado** (líder + seguidor) con `lerobot==0.7.1` en macOS sin quemar servos, sin golpes contra la mesa y verificando que todo responde antes de escribir o correr código propio.

---

## 0. Reglas de oro antes de enchufar nada

1. **Comprueba voltajes y etiqueta las fuentes:**
   - Revisa la pegatina de los servos de **ambos brazos** y de las **fuentes de alimentación**:
     - Configuración habitual SO-101: **Líder = 5V** (servos `STS3215` 7.4V/5V con reducción ligera) y **Seguidor = 12V** (servos `STS3215` 12V con más par), aunque algunos kits traen ambos a 5V.
   - **Nunca enchufes una fuente de 12V a servos de 5V**: los quema al instante.
   - Pon cinta adhesiva con rotulador (`LEADER 5V` / `FOLLOWER 12V`) en cada fuente y en cada cable USB antes de empezar.
2. **Sujeta el brazo al cortar corriente o cerrar scripts:**
   - Al terminar un script de LeRobot (`Ctrl+C`), se apaga el par de los servos (`disable_torque_on_disconnect=True`) y el seguidor **cae por gravedad**. Ten siempre una mano cerca del brazo al parar.
3. **Regleta a mano:**
   - Enchufa las fuentes en una regleta con interruptor accesible para cortar corriente en menos de 1 segundo si el brazo hace un movimiento raro.
4. **Fija las bases a la mesa:**
   - Usa las abrazaderas (clamps) del kit para sujetar ambos brazos a la mesa antes de dar corriente. Si la base no está sujeta, el brazo vuelca al moverse.

---

## 1. Inspección física (sin corriente)

Con ambos brazos desconectados de la corriente y del Mac:

- [x] **Rango libre sin tensión en cables:** mueve suavemente cada una de las 6 articulaciones a mano (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`). Comprueba que ningún cable queda tirante ni se pellizca en los topes.
- [x] **Identifica líder vs seguidor:**
  - El **líder** tiene el mango/gatillo de agarre manual (sin pinza de trabajo).
  - El **seguidor** tiene la pinza (gripper) en la punta.
- [x] **Conectores de placa controladora:** confirma que el cable daisy-chain que sale del motor 1 (`shoulder_pan`) está bien metido en la placa USB-TTL de cada brazo.

---

## 2. Requisito previo en Python (`lerobot[feetech,hardware]`)

En `robonurse`, los CLIs de hardware de LeRobot (`lerobot-find-port`, `lerobot-calibrate`, `lerobot-teleoperate`) necesitan los extras `feetech` y `hardware` (`feetech-servo-sdk`, `pyserial`, `pynput`, `deepdiff`).

Cuando instalemos `"lerobot[feetech,hardware]==0.7.1"` en `pyproject.toml` y ejecutemos `uv sync`, comprueba que el driver carga:

```bash
uv run python -c "import rustypot, serial; from lerobot.motors.feetech import FeetechMotorsBus; print('hardware deps ok')"
```

---

## 3. Identificar los puertos USB en macOS

Hazlo **de uno en uno** para no confundir qué puerto es cada brazo:

1. **Enchufa SOLO el cable USB del seguidor** (sin falta de enchufar todavía los 12V, o enchúfalo solo si la placa no enumera USB sin alimentación).
2. Ejecuta:
   ```bash
   uv run lerobot-find-port
   ```
   - Pulsa `Enter`, desconecta el cable USB del seguidor cuando te lo pida y vuelve a pulsar `Enter`.
   - Te imprimirá algo como: `/dev/tty.usbmodem58760431541`. **Apúntalo como `FOLLOWER_PORT`.**
3. Vuelve a conectar el seguidor y repite exactamente igual con el **líder**. **Apúntalo como `LEADER_PORT`.**

> **Nota macOS:** al reiniciar el Mac o cambiar de puerto USB-C del hub, el número `/dev/tty.usbmodem...` puede cambiar. Conecta siempre en el mismo puerto físico (o re-ejecuta `lerobot-find-port`).

---

## 4. ¿Hace falta `lerobot-setup-motors` en la Assembled Version?

En la **Assembled Version**, los servos suelen venir ya numerados con IDs `1..6` de fábrica. **No desmontes nada todavía**: pasa directamente al Paso 5 (`lerobot-calibrate`).

- Si `lerobot-calibrate` conecta y lee los 6 motores sin error -> los IDs ya están bien de fábrica.
- Solo si te da error de tipo `Missing motor IDs` o `There is no status packet` en algún motor, entonces sí tocaría revisar cableado o asignar IDs con `lerobot-setup-motors`.

---

## 5. Calibrar líder y seguidor (`lerobot-calibrate`, `use_degrees=True`)

Ahora sí: **enchufa la alimentación verificada** de cada brazo (respetando 5V vs 12V) con las bases sujetas a la mesa.

> **Qué hace exactamente `lerobot-calibrate`:**
> 1. Fija el `homing_offset` (qué tick `0..4095` equivale a tu `0°` físico en la pose neutra).
> 2. Registra los topes mecánicos reales (`range_min`, `range_max`) de cada articulación y de la pinza (`[0, 100]`).
> 3. Guarda el JSON de calibración localmente bajo `~/.cache/huggingface/lerobot/calibration/`.

### 5.1 Calibrar el seguidor (`robonurse_follower`)

```bash
uv run lerobot-calibrate \
    --robot.type=so101_follower \
    --robot.port=<FOLLOWER_PORT> \
    --robot.id=robonurse_follower \
    --robot.use_degrees=true
```

Sigue las instrucciones en pantalla:
1. Si ya existe una calibración previa en memoria de los servos, te preguntará si usarla o recalibrar desde cero. **Elige recalibrar** para garantizar que está en `use_degrees=true` y con tus topes reales.
2. **Pose neutra (medio recorrido):** coloca el brazo a mano en la posición intermedia de todas las articulaciones (brazo centrado, eslabones a ~90°/neutro, pinza a mitad) y pulsa `Enter`.
3. **Recorrido completo (topes):** mueve **suavemente cada articulación una por una** desde un tope mecánico hasta el otro (incluida la pinza: cerrada del todo -> abierta del todo) sin forzar. Cuando todas las barras hayan recorrido su rango, pulsa `Enter`.

### 5.2 Calibrar el líder (`robonurse_leader`)

```bash
uv run lerobot-calibrate \
    --teleop.type=so101_leader \
    --teleop.port=<LEADER_PORT> \
    --teleop.id=robonurse_leader \
    --teleop.use_degrees=true
```

Repite exactamente el mismo procedimiento (pose neutra -> `Enter` -> recorrer topes de las 6 articulaciones -> `Enter`).

---

## 6. Primera prueba de vida: teleoperación suave

Antes de lanzar teleop, **coloca líder y seguidor en una pose parecida** para evitar un salto inicial brusco al activar el par del seguidor.

```bash
uv run lerobot-teleoperate \
    --robot.type=so101_follower \
    --robot.port=<FOLLOWER_PORT> \
    --robot.id=robonurse_follower \
    --robot.use_degrees=true \
    --robot.max_relative_target=10 \
    --teleop.type=so101_leader \
    --teleop.port=<LEADER_PORT> \
    --teleop.id=robonurse_leader \
    --teleop.use_degrees=true
```

*(Nota: `--robot.max_relative_target=10` limita el salto máximo a `10°` por tick durante esta primera prueba para ir con máxima seguridad.)*

### Qué comprobar en esta prueba
- [ ] Al mover cada junta del **líder** despacio, la misma junta del **seguidor** se mueve en la **misma dirección** y sin tirones.
- [ ] Al abrir/cerrar el gatillo del líder, la pinza del seguidor abre y cierra limpiamente.
- [ ] No hay ruido raro, vibración excesiva ni calentamiento en los servos.
- [ ] Para parar: **sujeta el seguidor con una mano** y pulsa `Ctrl+C` en la terminal.

---

## 7. Problemas típicos en macOS (solución rápida)

| Síntoma | Causa probable | Solución |
|---|---|---|
| `PermissionError` o puerto no aparece | Cable USB solo de carga o driver | Usa cable USB de datos y prueba otro puerto del Mac (sin hub barato si falla). |
| `There is no status packet` | Fuente apagada / desconectada o cable daisy-chain suelto | Verifica LED de la placa controladora y voltaje de la fuente. |
| Una junta va al revés en teleop | Recorrido o calibración invertida en líder/seguidor | Repite `lerobot-calibrate` asegurando la misma pose neutra en ambos brazos. |
| El seguidor se mueve demasiado lento o "recortado" | `max_relative_target=10` es conservador | Normal en esta prueba; en `I3a` mediremos tus deltas reales para fijar `configs/so101_safety.json`. |

---

## 8. Siguiente paso una vez teleop funciona

Cuando el Paso 6 funcione suave:
1. Cerramos **`I3a`**: medimos deltas reales de teleop -> generamos `configs/so101_safety.json` + test de salto inseguro.
2. Pasamos a **`I3b`**: alineamos el brazo calibrado con MuJoCo (`configs/so101_sim_calibration.json`) y validamos `< 3 deg` en 3 poses held-out.
