# Euler

Un motor de física escrito desde cero en Rust, con un laboratorio 3D para jugar con él.

No es un motor para videojuegos. Es un lugar para experimentar con física computacional. Podés cambiar la gravedad en plena caída, frenar el tiempo, comparar dos métodos numéricos o prender las capas que muestran lo que normalmente no se ve: contactos, normales, cajas de colisión.

El primer gran objetivo es **Gravity Net**. Una esfera pesada cae sobre una tela colgada de sus cuatro esquinas, la estira, rebota y, si pesa demasiado, la rompe.

![Esferas en reposo sobre la grilla del sandbox](docs/review/e2-review-boot.png)

## Qué podés hacer hoy

- **Ver caer y chocar cuerpos rígidos.** Esferas, cajas y planos, con rotación, rebote y fricción.
- **Cambiar las leyes del mundo en vivo.** Gravedad, velocidad del tiempo, precisión del solver y método de integración, sin reiniciar.
- **Editar un cuerpo.** Hacé click en uno y cambiale la masa, el rebote o la fricción mientras se mueve.
- **Pausar y avanzar de a un paso.** Cada paso es 1/120 de segundo simulado.
- **Mirar adentro de la simulación.** Debug draw de cajas de colisión (AABB), puntos de contacto, normales y wireframe.
- **Leer la física en números.** Energía cinética, potencial y total, momento lineal y angular, cantidad de contactos y cuánto tarda cada paso.
- **Automatizar todo.** Un script puede manejar la ventana, sacar capturas y guardar la telemetría. Así se verifica cada etapa.

![Con debug draw de contactos, normales y AABBs](docs/review/e2-review-debug-on.png)

## Cómo correrlo

Necesitás [Rust](https://rustup.rs). El repo fija la versión en `rust-toolchain.toml` y `rustup` la instala solo. Por ahora está probado en macOS con Metal.

```sh
cargo run --release -p sandbox -- --preset falling-spheres
```

Otro preset disponible es `crowd`, con 1000 esferas.

### La ventana

| Zona | Qué hace |
|---|---|
| Izquierda, **PRESETS** | Elegís la escena. |
| Centro, viewport | La escena en 3D. Arriba a la izquierda dice a cuántos FPS dibuja, a cuántos Hz corre la física y si está simulando o en pausa. |
| Derecha, **WORLD** | Gravedad, escala de tiempo, substeps, iteraciones e integrador. |
| Derecha, **DEBUG DRAW** | Capas de depuración. |
| Derecha, **SELECTED BODY** | El cuerpo que clickeaste, con su masa, rebote, fricción, posición y velocidad. |
| Derecha, **TELEMETRY** | Energía, momento, contactos y tiempo por paso. |
| Abajo | Play o Pause, Step, Reset y velocidades de 0.1× a 2×. |

Con el mouse:
- **Arrastrar** sobre la escena orbita la cámara.
- **La rueda** hace zoom.
- **Hacer click** en un cuerpo lo selecciona.

Qué significa cada número y cada slider está explicado en [docs/ENGINE.md](docs/ENGINE.md).

### Sin ventana

El motor no depende de la parte gráfica. Hay ejemplos que corren en la terminal y escriben una línea JSON de telemetría por tick, en pantalla o en un archivo con `--telemetry out.json`:

```sh
# Euler explícito gana energía, semi-implícito la conserva
cargo run --release -p physics-core --example mass_spring -- --dt 0.1

# Torre de cajas, péndulo, caja en una rampa, 1000 esferas
cargo run --release -p physics-core --example stack
cargo run --release -p physics-core --example pendulum
cargo run --release -p physics-core --example slide
cargo run --release -p physics-core --example crowd
```

### Modo laboratorio

El sandbox acepta un script en RON. Cada línea dice en qué frame se ejecuta una acción:

```ron
[
    (300, SetDebug(Contacts, true)),
    (1030, SetGravity((0.0, 0.0, 0.0))),
    (1700, SetTimeScale(0.25)),
    (2400, Pause),
    (2460, Step),
    (2600, Capture("final")),
]
```

```sh
cargo run --release -p sandbox -- --preset falling-spheres \
  --script crates/sandbox/scripts/demo.ron \
  --capture out/ --telemetry out/telemetry.json
```

Los botones de la interfaz y los scripts usan exactamente el mismo camino de código. Lo que funciona en un script funciona con el mouse.

## Hoja de ruta

El MVP se construye en cinco etapas, cada una verificada antes de pasar a la siguiente. El detalle está en [docs/PLAN.md](docs/PLAN.md).

| Etapa | Qué trae | Estado |
|---|---|---|
| **E0** | El workspace, cuerpos libres, integradores de Euler y paso de tiempo fijo. | Listo |
| **E1** | El solver XPBD y los choques entre cuerpos rígidos. | Listo |
| **E2** | La ventana: renderer, cámara, inspector, telemetría y debug draw. | Listo |
| **E3** | Resortes, agarrar cuerpos con el mouse, los presets Chaos Theory y Newton's Cradle, y escenas en JSON para guardar y compartir. | En curso |
| **E4** | Telas con choques en las dos direcciones, desgarro y el preset **Gravity Net**. | Próximo |

Cuando termine E3 vas a poder:
- Agarrar cualquier cuerpo y revolearlo.
- Ver cómo dos péndulos dobles casi idénticos terminan haciendo cosas totalmente distintas.
- Guardar tu experimento como un archivo JSON y pasárselo a otra persona.

Con E4 llegan las telas. Una red se hunde más cuanto más pesa lo que cae, empuja de vuelta y se rompe si la tensión pasa un umbral.

### Después del MVP

Las ideas de [docs/SPEC.md](docs/SPEC.md) que siguen:

- **Más presets.**
  - The Wind Tunnel: una tela al viento.
  - Structural Collapse: torres que se derrumban.
  - Jelly World: objetos blandos que conservan su volumen.
  - Orbital Mechanics: gravedad entre cuerpos.
  - Probability Machine: una máquina de Galton.
  - Breaking Point: un puente que se rompe con carga.
- **Interacciones avanzadas.** Cuerpos blandos, telas que chocan consigo mismas y detección continua de colisiones para objetos muy rápidos.
- **Física euleriana.** Fluidos en grilla, con vórtices y viscosidad, en el preset Vortex Laboratory.
- **GPU y web.** Compute shaders para escenas enormes y una versión en el navegador con WebAssembly y WebGPU.

## Cómo está armado

```mermaid
flowchart LR
    S[sandbox<br/>ventana, UI, scripts] --> R[renderer<br/>wgpu, cámara, shaders]
    S --> P[presets<br/>escenas]
    S --> C[physics-core<br/>el motor]
    R --> C
    P --> C
```

| Crate | Qué tiene |
|---|---|
| `physics-core` | El motor: mundo, cuerpos, integradores, colisiones, solver XPBD y telemetría. Solo depende de `glam` y `serde`. Nunca sabe que existe una ventana. |
| `renderer` | Dibuja una foto del mundo por frame con wgpu. Nunca modifica la física. |
| `presets` | Cada escena, armada solo con la API pública del motor. |
| `sandbox` | La aplicación: ventana, interfaz, scripts, capturas y telemetría. |

## Cómo sabemos que funciona

- **Tests contra soluciones analíticas.** Caída libre contra la fórmula exacta, energía de un resorte, conservación del momento angular, período de un péndulo. Se corren con `cargo test --workspace`.
- **Determinismo.** La misma escena con las mismas entradas da los mismos bits, siempre.
- **Lanes.** Cada etapa corre diez pruebas sobre el binario real, con capturas y telemetría, y cada una tiene una condición numérica de aprobación.
- **Rendimiento medido.** Con 1000 esferas, un paso de física tarda 3.5 ms y el p95 de frame es 8.6 ms, contra un límite de 16.7 ms. Los números están en [docs/perf.md](docs/perf.md).

## Documentos

- [docs/ENGINE.md](docs/ENGINE.md) explica cómo funciona el motor y qué significa cada cosa de la interfaz.
- [docs/SPEC.md](docs/SPEC.md) es la especificación original del proyecto.
- [docs/PLAN.md](docs/PLAN.md) es el plan del MVP, etapa por etapa, con su evidencia.
- [docs/perf.md](docs/perf.md) son las mediciones de rendimiento.
