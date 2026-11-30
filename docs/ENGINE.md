# Cómo funciona Euler

Este documento explica el motor partiendo de lo que ves en la pantalla. Cada sección arranca por un control o un número de la interfaz, dice qué significa físicamente y después cómo lo calcula el motor.

Es la versión aplicada de [SPEC.md](SPEC.md). La spec es la idea original. Este documento describe lo que está construido, o en construcción, y marca dónde nos apartamos de la spec y por qué. Las unidades son siempre del SI: metros, kilogramos, segundos, joules. El eje Y apunta hacia arriba.

## 1. El modelo mental: mundo, tick y frame

En Euler hay dos relojes que no hay que mezclar.

- **El tick** es un paso de la física. Siempre dura lo mismo, 1/120 de segundo simulado. Cada tick, el motor mueve todos los cuerpos y resuelve sus choques.
- **El frame** es un dibujo en pantalla. Depende de tu monitor y puede durar cualquier cosa.

El overlay de arriba a la izquierda muestra los dos, por ejemplo `120 FPS · 120 Hz · SIMULATING`.
- **FPS** son los frames por segundo, o sea cuántas veces se dibuja la escena.
- **Hz** son los ticks por segundo de tiempo real, o sea cuántas veces avanza la física. A velocidad 1× da unos 120. En 0.25× da unos 30, y en pausa debería dar 0 (hoy no lo hace, se corrige en E3).

```mermaid
flowchart LR
    F[Frame nuevo] --> A[Acumulador suma<br/>el tiempo real x escala]
    A --> T{¿Alcanza para<br/>un tick de 1/120 s?}
    T -- sí --> K[Correr un tick]
    K --> A
    T -- no --> D[Dibujar, interpolando<br/>entre los dos últimos ticks]
```

¿Por qué un paso fijo? Porque así la física da el mismo resultado en una pantalla de 60 Hz, en una de 144 Hz o con frames irregulares. Hay un test que lo prueba. Si un frame tarda mucho, se corren como máximo 8 ticks y el resto del tiempo se descarta. La simulación se pone lenta en vez de entrar en una espiral donde cada frame tiene más atraso que el anterior.

Como los ticks no coinciden con los frames, el renderer dibuja una posición intermedia entre los dos últimos ticks. Eso es la interpolación, y por eso el movimiento se ve suave aunque los relojes no estén alineados.

**Determinismo.** La física corre en un solo hilo y recorre los cuerpos siempre en el mismo orden. Con la misma escena y las mismas acciones da los mismos bits, en cada corrida. Por eso un script puede reproducir una sesión exacta, y por eso las pruebas pueden comparar archivos byte por byte.

## 2. Barra inferior: controlar el tiempo

| Control | Qué hace |
|---|---|
| **Play / Pause** | Detiene o reanuda los ticks. La cámara y la interfaz siguen respondiendo. |
| **Step** | Corre exactamente un tick, o sea 1/120 s simulado, esté en pausa o no. |
| **Reset** | Reconstruye el preset desde cero y conserva la cámara y las capas de debug. |
| **0.1× a 2×** | La escala de tiempo. A 0.25×, un segundo real equivale a 0.25 s simulados. El tick sigue durando 1/120 s, lo que cambia es cuántos ticks se corren por segundo. Por eso la física es idéntica en cámara lenta. |

## 3. Panel WORLD: las leyes del universo

### Gravity

Es un vector en m/s², y por defecto vale `(0, -9.81, 0)`. Podés cambiarle la dirección o ponerla en cero en plena caída. Con gravedad cero, cada cuerpo que no está tocando nada sigue en línea recta a velocidad constante, que es la primera ley de Newton.

### Time scale

Es el mismo valor que los botones de la barra inferior, pero como slider continuo entre 0 y 2.

### Integrator

Elige cómo pasa el motor de "acá estoy y a esta velocidad voy" a "acá voy a estar dentro de un tick".

- **ExplicitEuler.** Primero mueve la posición con la velocidad vieja y después actualiza la velocidad. Es el método de Euler de los libros. Es simple, pero agrega energía de la nada. Un resorte simulado así oscila cada vez más fuerte. Con `dt = 0.1 s`, después de 20 s tiene 7.3 veces la energía con la que empezó.
- **SemiImplicitEuler**, el valor por defecto. Primero actualiza la velocidad y después mueve la posición con la velocidad nueva. Cambiar ese orden alcanza para que la energía oscile alrededor del valor correcto en vez de crecer. El mismo resorte termina entre 0.9 y 1.1 veces la energía inicial.

Para verlo vos mismo, corré `cargo run --release -p physics-core --example mass_spring -- --dt 0.1`.

Una aclaración sobre el nombre del proyecto. El **método** de Euler, que es este integrador, no es lo mismo que la **descripción** euleriana, que observa magnitudes en puntos fijos del espacio y se usa para fluidos. Hoy el motor es lagrangiano, porque sigue a cada cuerpo. Los fluidos eulerianos en grilla están planeados para después del MVP. La spec lo explica en su sección 1.

### Substeps e Iterations

Estos dos sliders controlan la **precisión del solver**, la parte del motor que hace cumplir las reglas: que dos cuerpos no se atraviesen, que un péndulo mantenga su largo, que una tela no se estire de más.

- **Substeps.** Cada tick se parte en esta cantidad de pasos más chicos. Por defecto son 10, así que cada substep dura 1/1200 s.
- **Iterations.** Cuántas veces se recorren todas las reglas dentro de cada substep. Por defecto es 1.

Más de cualquiera de los dos da más precisión y cuesta más tiempo de CPU. La spec proponía 2 substeps y 8 iteraciones. Medimos todas las combinaciones, y partir el tiempo rinde mucho más que repetir:

| Substeps / iteraciones | Una torre de cajas se desvía, a 30 s | Un péndulo de 5° conserva, a 20 s | Tick con 1000 esferas |
|---|---|---|---|
| 2 / 8 | 160 mm | 3.52° | no medido |
| 10 / 1 | 46 mm | 4.66° | 3.33 ms |
| 20 / 1 | 3 mm | 4.83° | 6.08 ms |

10 / 1 es la mayor precisión que entra cómoda en el presupuesto de 4 ms por tick. Algunas escenas que necesitan conservar mejor la energía, como los péndulos de E3, piden más substeps por su cuenta.

## 4. El solver: XPBD

Todo lo que es una regla entre cuerpos lo resuelve un único solver, **XPBD** (Extended Position Based Dynamics). Eso incluye un contacto, una articulación, un resorte y, en E4, cada hilo de una tela. Seguimos a Müller y otros, *Detailed Rigid Body Simulation with Extended Position Based Dynamics*, 2020.

La idea es simple. En vez de calcular fuerzas y esperar que los cuerpos terminen donde deben, el solver mueve las posiciones directamente para que cumplan cada regla, y después deduce de esa corrección la velocidad que tuvo que haber.

Cada substep hace esto:

```mermaid
flowchart TD
    P[1. Predecir: mover cada cuerpo<br/>con su velocidad y la gravedad] --> C[2. Detectar contactos]
    C --> S[3. Corregir posiciones para<br/>cumplir cada regla]
    S --> V[4. Pasada de velocidades:<br/>rebote y fricción]
```

**La compliance.** Cada regla tiene una compliance, que es la inversa de la rigidez. Con compliance 0 la regla es rígida, como un contacto o una barra de péndulo. Con compliance mayor que 0 la regla es elástica: un resorte de rigidez `k` es una regla de distancia con compliance `1/k`. Lo bueno de XPBD es que la rigidez no depende de cuántos substeps o iteraciones uses. Un resorte de 100 N/m se comporta como tal con 5 substeps o con 40. En los resortes clásicos no pasa, y por eso las telas rígidas suelen explotar.

**Rotación.** Cuando una regla empuja un punto que no es el centro de un cuerpo, el solver reparte la corrección entre mover y girar el cuerpo, según su masa y su inercia en esa dirección. Por eso una caja que cae de canto termina girando.

**Por qué un solo solver.** La spec metía XPBD recién en la fase 3, para articulaciones. Lo adelantamos a E1 para los cuerpos rígidos. Así, en E4, la tela y la esfera de Gravity Net se empujan mutuamente dentro del mismo sistema, sin dos motores que se pasen la pelota.

## 5. Choques: cómo se detectan

La detección se hace en dos fases, para no comparar cada cuerpo con todos los demás.

1. **Fase amplia.** Cada cuerpo tiene una caja alineada a los ejes que lo envuelve, su **AABB**. El motor ordena esas cajas sobre un eje y descarta rápido los pares que no se pueden tocar. Es el algoritmo *sweep and prune*.
2. **Fase fina.** Para los pares que quedan, calcula el punto de contacto exacto, la **normal**, que es la dirección en la que se empujan, y la profundidad. Los pares soportados son:
   - esfera con esfera,
   - esfera con plano,
   - esfera con caja,
   - caja con plano,
   - caja con caja, que usa el teorema del eje separador y recorta las caras para obtener varios puntos de contacto.

Las capas de **DEBUG DRAW** muestran justamente esto:

| Capa | Qué ves | Para qué sirve |
|---|---|---|
| **AABBs** | Las cajas de la fase amplia. | Ver qué pares considera el motor. |
| **Contacts** | Un punto por cada contacto activo. | Ver dónde se tocan los cuerpos. |
| **Normals** | Una línea desde cada contacto en la dirección del empuje. | Ver hacia dónde empuja cada choque. |
| **Wireframe** | La malla de cada cuerpo, sin relleno. | Ver la geometría y la rotación. |

Prender o apagar una capa nunca cambia la física. Hay una prueba que compara la telemetría con y sin capas.

## 6. Panel SELECTED BODY: un cuerpo

Hacé click en un cuerpo para seleccionarlo. Los campos son:

| Campo | Qué significa |
|---|---|
| **Body** | El índice del cuerpo en el mundo. |
| **Shape** | Esfera, caja o plano, con sus medidas. |
| **Mass** | Masa en kg. No aparece en los cuerpos estáticos, como el piso, que se tratan como de masa infinita. Duplicar la masa no cambia cómo cae algo, que es lo de Galileo, pero sí cuánto empuja a otros al chocar. |
| **Restitution** | Cuánto rebota, entre 0 y 1. Con 0 el cuerpo se queda pegado al chocar. Con 1 rebota a la misma altura, en un choque perfectamente elástico. Por ejemplo, con 0.5 sale con la mitad de la velocidad con la que llegó. |
| **Friction μs, μd** | Los coeficientes de Coulomb. **μs**, estático, dice cuánto cuesta empezar a deslizar. **μd**, dinámico, frena lo que ya desliza. Una caja sobre una rampa queda quieta si la tangente de la inclinación es menor que μs. |
| **Position, Velocity, Speed** | Posición en m, velocidad en m/s y su módulo. |

**Cómo se combinan dos materiales.** Cuando chocan dos cuerpos, el contacto usa el promedio de sus coeficientes. Una esfera con restitución 1 que cae sobre un piso con 0.5 rebota con 0.75.

**Rebote y fricción en el solver.** Los dos se aplican en la pasada de velocidades, el paso 4 del substep. La fricción estática también vive ahí, y eso tiene un costo medido. Una caja en una rampa de 15° que debería estar quieta se arrastra a 3.9 mm/s. Está anotado como debilidad conocida y tiene un arreglo candidato en el plan.

## 7. Panel TELEMETRY: la física en números

Este panel es el "debugger científico" de la spec. No dice solamente que algo se ve bien. Dice si tiene sentido físico.

| Número | Qué es | Cómo se calcula |
|---|---|---|
| **Kinetic** | Energía de movimiento, en J. | Para cada cuerpo, `½ m v²` de traslación más `½ ωᵀ I ω` de rotación. |
| **Potential** | Energía por altura, en J. | `m g h`, con la altura medida desde y = 0. |
| **Total** | La suma de las dos. | Sin choques ni fricción, debería quedarse quieta. |
| **Drift** | Cuánto cambió la energía total desde el primer tick después de cargar o resetear, en porcentaje. | `(E − E₀) / |E₀|` |
| **Momentum** | Momento lineal, en kg·m/s. | `Σ m v`. Sin gravedad ni piso, se conserva exacto. |
| **Ang. mom.** | Momento angular, en kg·m²/s. | `Σ (r × m v + I ω)`, alrededor del origen. |
| **Bodies** | Cuántos cuerpos hay, contando el piso. | |
| **Contacts** | Cuántos contactos activos hubo en el último tick. | |
| **Tick** | Cuánto tardó la CPU en calcular un tick, en ms. | Para ir a 120 Hz tiene que quedar bien debajo de 8.3 ms. |

**Cómo leer el Drift.** Es la métrica que más se presta a confusión. Si los cuerpos chocan con restitución menor que 1 o hay fricción, la energía se pierde **a propósito**, igual que en el mundo real. En `falling-spheres` el Drift llega a −80 %, y eso no es un error numérico, es energía que se fue en los rebotes. El Drift mide error del método solo en escenas sin pérdidas, como un péndulo o un resorte. E3 le cambia el nombre para que no parezca un error.

## 8. Presets y escenas

Un preset es una escena armada solo con la API pública del motor. No tiene física propia. Hoy hay dos:

- **falling-spheres.** Una grilla de 7 por 7 esferas que caen desde entre 0.5 y 1.5 m sobre un piso. Es la escena para mirar rebotes, contactos y el panel de energía.
- **crowd.** 1000 esferas apiladas. Es la escena para medir rendimiento.

**Lo que trae E3.**
- **Chaos Theory.** Dos péndulos dobles que arrancan a una millonésima de radián de distancia. Al principio se mueven igual, y a los pocos segundos sus trayectorias se separan por completo. Es la sensibilidad a las condiciones iniciales que define al caos, y una estela dibuja el recorrido de cada uno.
- **Newton's Cradle.** La fila de bolas colgadas. Sirve para estudiar cómo se transmiten el momento y la energía. Es difícil para un solver como el nuestro, que tiende a repartir el golpe entre todas las bolas en vez de pasárselo a la última. Lo vamos a medir y a reportar tal cual dé.
- **Escenas en JSON.** Toda escena se puede guardar en un archivo, editar a mano y cargar con `--scene archivo.json`. Si un archivo tiene un error, la ventana muestra cuál campo falla y sigue funcionando. El archivo guarda la frecuencia del tick como `tickRateHz: 120` y no como `0.008333`, porque ese decimal no da exactamente el mismo número en la computadora y rompería el determinismo.
- **Resortes y agarre con el mouse.** Agarrar un cuerpo crea una regla temporal entre el punto que clickeaste y el cursor. El cuerpo te sigue con su inercia, y al soltarlo cae libre.

## 9. Telas y Gravity Net (E4)

Una tela es una grilla de partículas unidas por reglas de distancia, todas resueltas por el mismo solver XPBD. Hay tres tipos de reglas, y cada una con su propia compliance:

| Regla | Une | Controla |
|---|---|---|
| **Structural** | Cada partícula con sus vecinas en horizontal y vertical. | Cuánto se estira la tela. |
| **Shear** | Las diagonales. | Cuánto se deforma en rombo. |
| **Bending** | Partículas a dos lugares de distancia. | Cuánto le cuesta doblarse. Es la diferencia entre seda y lona. |

**Pins.** Son partículas fijas, de masa infinita, y de ahí cuelga la tela.

**Acoplamiento.** Es cómo se afectan la tela y los cuerpos rígidos entre sí.
- En el modo **de dos vías**, la tela frena a la esfera y la esfera hunde a la tela. Como el solver es uno solo, el empuje también puede hacer girar al cuerpo.
- En el modo **de una vía**, la tela se deforma pero la esfera cae como si la tela no existiera. Sirve para comparar.

**Desgarro.** XPBD calcula la fuerza que hace cada regla. Cuando la fuerza de un hilo structural supera el umbral `tear_threshold`, ese hilo se corta.

**Gravity Net** junta todo eso. Una esfera de 4 kg cae sobre una tela de 40 por 40 colgada de sus esquinas. La tela se hunde, la esfera rebota y se acomoda. Con una esfera de 200 kg y el desgarro activado, la atraviesa. Las pruebas de E4 miden que el hundimiento crezca con la masa, que ninguna partícula termine dentro de la esfera y que las fuerzas en los pins sumen el peso de la tela.

## 10. Scripts, capturas y telemetría

Todas las acciones de la interfaz son un mismo tipo de comando, `UiCommand`. El botón Pause y la línea `(2400, Pause)` de un script ejecutan exactamente el mismo código. Con eso se consiguen tres cosas:

- **Reproducir sesiones.** Un script en RON lista comandos con el frame en el que se ejecutan.
- **Verificar sin manos.** `--capture <carpeta>` guarda un PNG en cada `Capture("nombre")` del script, y `--telemetry <archivo>` escribe una línea JSON por tick. Así se prueba cada etapa sobre el binario real.
- **Grabar demos.** El video de cada etapa se graba mientras corre un script.

Los comandos disponibles hoy son estos:
- `Pause`, `Resume`, `Step`, `Reset`, `LoadPreset`.
- `SetGravity`, `SetTimeScale`, `SetSubsteps`, `SetIterations`, `SetIntegrator`.
- `Select`, `SetMass`, `SetRestitution`, `SetFriction`.
- `Orbit`, `Spin`, `Zoom`, `SetDebug`.
- `Capture`, `Quit`.

## 11. Rendimiento

Las mediciones son en un Apple M5. El detalle está en [perf.md](perf.md).

| Medida | Resultado | Límite |
|---|---|---|
| Un tick con 1000 esferas en contacto | 3.5 ms | 4 ms |
| Frame del sandbox con 1000 esferas, p95 | 8.6 ms | 16.7 ms, o sea 60 FPS |

Hay dos reglas de arquitectura que cuidan estos números. El tick no pide memoria nueva: reutiliza la que ya tiene. Y el motor no depende de nada gráfico.

## 12. Dónde nos apartamos de la spec

| Spec | Euler | Por qué |
|---|---|---|
| XPBD en la fase 3. | XPBD desde E1, para todo. | Un solo solver permite el acoplamiento de dos vías en las telas sin reescribir nada. |
| 2 substeps y 8 iteraciones. | 10 substeps y 1 iteración. | Medido. Partir el tiempo da mucha más precisión por el mismo costo. |
| Desgarro en la fase 5. | Desgarro en E4. | Gravity Net lo necesita, y XPBD ya calcula la fuerza de cada hilo. |
| `timestep: 0.008333` en el JSON. | `tickRateHz: 120`. | El decimal no reproduce exacto el mismo número y rompería el determinismo. |
| La inercia como matriz 3×3. | La inercia como sus tres ejes principales. | Es igual de exacto para estas formas, y más simple y rápido. |
