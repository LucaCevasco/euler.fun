# Project Euler — Interactive Physics Engine

*Technical specification · v0.1 · Nombre provisional*

La idea sería construir un **motor de simulación física generalista, desarrollado desde cero**, acompañado de un entorno visual interactivo donde experimentar con distintos fenómenos físicos, modificar sus parámetros en tiempo real y observar cómo evolucionan los sistemas.

Lo imagino como una combinación entre un physics engine, un laboratorio experimental y un sandbox creativo. No necesariamente orientado a videojuegos, sino a explorar la física computacional como un fin en sí mismo.
**Cloth simulation**
*Telas, deformaciones y colisiones.*
**Rigid bodies**
*Colisiones, gravedad y estructuras.*
**Chaotic systems**
*Péndulos y sistemas dinámicos.*
**Fluid dynamics**
*Fluidos, vórtices y campos vectoriales.*

## 1. Fundamentos del motor

Hay una distinción matemática importante para definir la arquitectura:

- **Método de Euler:** algoritmo de integración numérica para evolucionar un sistema físico en el tiempo.
- **Descripción euleriana:** estudia magnitudes físicas en puntos fijos del espacio, utilizada especialmente en dinámica de fluidos.
- **Descripción lagrangiana:** sigue individualmente los cuerpos o partículas a medida que se desplazan por el espacio.

Para lo que proponés, desarrollaría un **motor híbrido**, inicialmente lagrangiano, con integración semiimplícita de Euler y una arquitectura que permita incorporar posteriormente simulaciones eulerianas sobre grillas.

Esto permite soportar cuerpos rígidos, telas, resortes, partículas y, eventualmente, fluidos dentro del mismo entorno de simulación, sin forzar a todos los fenómenos a utilizar el mismo algoritmo.

## 2. Stack tecnológico

Elegiría **Rust** como lenguaje principal. Es un proyecto ideal para trabajar con matemática aplicada, optimización de memoria, concurrencia, programación de bajo nivel y GPU.

| Componente | Tecnología |
|---|---|
| Physics engine | Rust |
| Renderizado 3D | wgpu |
| Shaders | WGSL |
| Álgebra lineal | glam |
| Interfaz gráfica | egui |
| Ventana y eventos | winit |
| Serialización de escenas | Serde + JSON |
| Paralelización futura | Rayon |
| Benchmarks | Criterion |
| Plataforma inicial | Desktop nativo |
| Plataforma futura | WebAssembly + WebGPU |

No utilizaría Unity, Unreal, Rapier ni otros motores físicos para resolver la simulación principal. La parte interesante del proyecto es precisamente implementar los algoritmos.

Sí utilizaría librerías auxiliares para renderizado, operaciones vectoriales y UI: no tiene sentido reinventar toda la infraestructura gráfica para construir un motor de física.

## 3. Arquitectura del sistema

El motor debe funcionar independientemente de la aplicación gráfica. Esto permitirá ejecutar simulaciones headless, escribir tests físicos, generar benchmarks o eventualmente utilizarlo como librería en otros proyectos.

```mermaid
flowchart TD
    A[Interactive Sandbox] --> B[Scene Manager]
    A --> C[Inspector & Controls]
    C --> D[Simulation World]
    B --> D
    D --> E[Rigid Body Solver]
    D --> F[Cloth & Soft Body Solver]
    D --> G[Eulerian Grid Solver]
    E <--> H[Collision & Coupling System]
    F <--> H
    G <--> H
    D --> I[State Snapshot]
    I --> J[wgpu Renderer]
    I --> K[Telemetry & Debugger]
```

### Estructura del repositorio

```text
project-euler/
├── Cargo.toml
├── crates/
│   ├── physics-core/
│   │   ├── math/
│   │   ├── world/
│   │   ├── rigid_body/
│   │   ├── integrators/
│   │   ├── collision/
│   │   ├── constraints/
│   │   ├── cloth/
│   │   ├── soft_body/
│   │   ├── fluids/
│   │   └── coupling/
│   ├── renderer/
│   ├── sandbox/
│   └── presets/
├── assets/
│   ├── shaders/
│   └── scenes/
├── tests/
├── benches/
└── docs/
    ├── SPEC.md
    └── PHYSICS.md
```

Las dependencias deben ser unidireccionales: el renderer y el sandbox dependen del motor, pero el motor nunca debe depender de ellos.

## 4. Physics Core

### 4.1. Rigid bodies

Cada cuerpo rígido posee un estado translacional y rotacional, además de propiedades físicas y una geometría de colisión.

```rust
pub struct RigidBody {
    pub position: Vec3,
    pub orientation: Quat,

    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,

    pub force: Vec3,
    pub torque: Vec3,

    pub inverse_mass: f32,
    pub inverse_inertia_local: Mat3,

    pub collider: Collider,
    pub material: PhysicsMaterial,
    pub body_type: BodyType,
}

pub enum BodyType {
    Static,
    Dynamic,
    Kinematic,
}

pub enum Collider {
    Sphere { radius: f32 },
    Box { half_extents: Vec3 },
    Plane { normal: Vec3, offset: f32 },
}
```

El sistema debe contemplar:

- Gravedad y fuerzas externas.
- Rotación y torque.
- Conservación del momento lineal y angular cuando corresponda.
- Fricción estática y dinámica.
- Restitución y transferencia de energía.
- Cuerpos estáticos, dinámicos y cinemáticos.

### 4.2. Integración numérica

El motor implementará inicialmente **Semi-Implicit Euler** como integrador por defecto.

La aceleración se obtiene mediante la segunda ley de Newton:

$$
\mathbf{a}=\frac{\mathbf{F}}{m}
$$

A continuación, se actualiza primero la velocidad y después la posición:

$$
\mathbf{v}_{t+\Delta t}=\mathbf{v}_t+\mathbf{a}_t\Delta t
$$

$$
\mathbf{x}_{t+\Delta t}=\mathbf{x}_t+\mathbf{v}_{t+\Delta t}\Delta t
$$

Para la rotación se utilizarán cuaterniones, el tensor de inercia y las ecuaciones de Newton-Euler, contemplando el término giroscópico.

La integración semiimplícita sigue siendo sencilla de implementar, pero suele tener un mejor comportamiento energético que Euler explícito en sistemas oscilatorios.

Un diferencial interesante del proyecto sería permitir cambiar de integrador en tiempo real y comparar sus resultados.

**Laboratorio de integración numérica.** Sistema masa-resorte ideal sin amortiguación ($k = m = 1$, $x_0 = 1$, $v_0 = 0$), 20 s simulados. Con Euler explícito la energía relativa $E/E_0$ crece en cada paso (factor $1+\Delta t^2$), mientras que con Euler semiimplícito oscila acotada alrededor de 1. Con $\Delta t$ entre 0,02 s y 0,2 s, el sandbox muestra ambas curvas y la energía final de cada método.

Integradores adicionales previstos: Explicit Euler, Verlet y Runge-Kutta 4. Cada uno deberá tener documentadas sus limitaciones y compatibilidad con los solvers de restricciones.

## 5. Simulation Pipeline

La simulación debe correr con un timestep fijo, independientemente del framerate del renderizado.

Configuración inicial propuesta:

| Parámetro | Valor |
|---|---:|
| Render target | 60 FPS |
| Physics tick | 120 Hz |
| Fixed timestep | 1/120 s |
| Solver substeps | 2 |
| Solver iterations | 8 |
| Gravedad terrestre | −9,81 m/s² |
| Sistema de coordenadas | Y-up, right-handed |
| Unidades | SI: metros, kg, segundos |

```mermaid
flowchart TD
    A[Physics Tick] --> B[Apply External Forces]
    B --> C[Integrate Velocities]
    C --> D[Predict Transforms]
    D --> E[Broad Phase Collision]
    E --> F[Narrow Phase Collision]
    F --> G[Generate Constraints]
    G --> H[Solve Contacts and Constraints]
    H --> I[Reconstruct Velocities]
    I --> J[Apply Restitution and Friction]
    J --> K[Commit State]
    K --> L[Publish Snapshot]
```

Se utilizará un acumulador temporal para desacoplar ambos loops, con interpolación visual entre estados físicos y un límite de ticks por frame para evitar sobrecargas acumulativas.

La arquitectura permitirá ejecutar la física en otro thread más adelante, pero el MVP debe ser single-threaded para facilitar debugging y reproducibilidad.

## 6. Collision Detection

El sistema de colisiones se dividirá en tres capas.
- **Broad phase:** identificar pares potencialmente colisionantes mediante AABB y sweep and prune.
- **Narrow phase:** calcular si realmente colisionan, la normal, la profundidad y los puntos de contacto.
- **Contact solver:** resolver penetraciones, impulsos, restitución y fricción respetando las masas e inercias.

Algoritmos previstos:

| Algoritmo | Aplicación | Etapa |
|---|---|---|
| Sphere–Sphere | Esferas | MVP |
| Sphere–Plane | Superficies | MVP |
| Sphere–OBB | Esfera contra caja rotada | MVP |
| OBB–Plane | Cajas contra suelo | MVP |
| SAT | Caja contra caja | MVP |
| GJK + EPA | Geometrías convexas generales | V2 |
| BVH | Meshes y escenas complejas | V2 |
| Continuous Collision Detection | Objetos de alta velocidad | V2 |

La detección continua será importante para evitar el *tunneling*, cuando un objeto atraviesa una superficie entre dos pasos de simulación sin que se detecte la colisión.

## 7. Cloth Simulation

Este sería uno de los módulos centrales del proyecto y probablemente uno de los más entretenidos visualmente.

Una tela se representa mediante una malla de partículas conectadas por restricciones físicas. Cada vértice posee masa, posición y velocidad.

Implementaría Extended Position-Based Dynamics (**XPBD**) para resolver las restricciones. A diferencia de un sistema tradicional de masa-resorte, permite trabajar con materiales rígidos y elásticos reduciendo la dependencia de su rigidez respecto al timestep y la cantidad de iteraciones.

### Modelo matemático

Para dos partículas conectadas, la restricción de distancia se define como:

$$
C(\mathbf{x}_i,\mathbf{x}_j)=
\|\mathbf{x}_i-\mathbf{x}_j\|-L_0
$$

Donde $L_0$ es la distancia original entre ambas partículas.

XPBD incorpora un parámetro de compliance, inversamente relacionado con la rigidez:

$$
\tilde{\alpha}=\frac{\alpha}{\Delta t^2}
$$

El solver calcula iterativamente las correcciones necesarias para satisfacer las restricciones.

```rust
pub struct Cloth {
    pub particles: Vec<Particle>,
    pub triangles: Vec<[u32; 3]>,
    pub constraints: Vec<Constraint>,
    pub material: ClothMaterial,
}

pub struct Particle {
    pub position: Vec3,
    pub previous_position: Vec3,
    pub velocity: Vec3,
    pub inverse_mass: f32,
}

pub struct ClothMaterial {
    pub stretch_compliance: f32,
    pub shear_compliance: f32,
    pub bending_compliance: f32,
    pub damping: f32,
    pub friction: f32,
    pub tear_threshold: Option<f32>,
}
```

### Interacción entre telas y cuerpos rígidos
*Interacción bidireccional: el cuerpo deforma la tela y la tela ejerce una fuerza de reacción sobre el cuerpo.*

La interacción debe soportar dos modalidades:

- **One-way coupling:** el objeto modifica la tela, pero la tela no afecta al objeto.
- **Two-way coupling:** ambos intercambian fuerzas y momento. Una tela puede sostener, frenar o hacer rebotar un objeto.

Para la segunda modalidad, los contactos deben resolverse mediante restricciones compartidas entre las partículas de la tela y los grados de libertad del cuerpo rígido, incluyendo su inercia rotacional.

Features adicionales: viento, self-collision, tearing, diferentes densidades, elasticidad configurable y puntos de anclaje dinámicos.

## 8. Eulerian Fluid System

Esta sería la extensión más ambiciosa desde el punto de vista matemático, y la que convertiría al proyecto en un motor verdaderamente híbrido euleriano-lagrangiano.

El espacio se discretizará mediante una MAC Grid, almacenando presión en el centro de las celdas y componentes de velocidad en sus caras.

El modelo físico estará basado en las ecuaciones de Navier-Stokes para fluidos incompresibles:

$$
\frac{\partial \mathbf{u}}{\partial t}
+(\mathbf{u}\cdot\nabla)\mathbf{u}
=-\frac{1}{\rho}\nabla p
+\nu\nabla^2\mathbf{u}
+\mathbf{f}
$$

$$
\nabla\cdot\mathbf{u}=0
$$

```mermaid
flowchart TD
    A[Velocity Field] --> B[External Forces]
    B --> C[Advection]
    C --> D[Diffusion]
    D --> E[Pressure Poisson Solver]
    E --> F[Velocity Projection]
    F --> G[Updated Velocity Field]
    G --> H[Advect Density]
    G --> I[Fluid Solid Coupling]
```

Empezaría con un fluido 2D antes de extenderlo a tres dimensiones. La interacción con objetos sólidos comenzaría con obstáculos estáticos y posteriormente incorporaría objetos dinámicos afectados por la presión del fluido.

## 9. Simulation Presets

Cada preset debe ser una escena declarativa, construida utilizando las APIs públicas del motor. No debe implementar su propia física.

**01 — Gravity Net**

Una tela suspendida sobre la que se arrojan objetos de diferentes masas, velocidades y geometrías. Puede actuar como red, trampolín o romperse por exceso de tensión.
*Cloth · Rigid bodies · Coupling*

**02 — The Wind Tunnel**

Una tela suspendida expuesta a ráfagas de viento. El usuario modifica la dirección, intensidad y turbulencia. Inicialmente con fuerzas procedurales y posteriormente con un fluido simulado.
*Cloth · Force fields*

**03 — Chaos Theory**

Varios péndulos dobles que comienzan con diferencias angulares minúsculas. Permite visualizar cómo divergen sus trayectorias con el tiempo.
*Constraints · Chaos · Trajectories*

**04 — Structural Collapse**

Torres de bloques que pueden ser derribadas mediante objetos o terremotos simulados. Sirve también para evaluar la estabilidad del contact solver.
*Rigid bodies · Friction · Stacking*

**05 — Jelly World**

Objetos deformables que conservan aproximadamente su volumen, rebotan, se comprimen y recuperan su forma.
*Soft bodies · Volume constraints*

**06 — Vortex Laboratory**

Un fluido que circula alrededor de obstáculos, permitiendo observar la formación de vórtices y modificar su viscosidad.
*Eulerian grid · Fluid dynamics*

**07 — Orbital Mechanics**

Un sistema de cuerpos celestes sometidos a atracción gravitatoria mutua. Permite alterar masas, velocidades y condiciones orbitales.
*N-body · Gravity · Energy conservation*

**08 — Newton's Cradle**

Un péndulo de Newton configurable para estudiar conservación del momento y transferencia de energía.
*Momentum · Restitution · Constraints*

**09 — Probability Machine**

Una máquina de Galton donde cientos de esferas forman una distribución estadística emergente a partir de interacciones físicas individuales.
*Collision · Emergent behavior · Statistics*

**10 — Breaking Point**

Un puente suspendido al que se le agregan cargas hasta provocar la ruptura de sus componentes.
*Stress · Constraints · Destruction*

## 10. User Interface

Estéticamente iría por algo minimalista, oscuro y científico. Una mezcla entre Blender y un laboratorio de simulación, sin texturas innecesariamente complejas.

El objetivo es que la física sea la protagonista.

Mockup conceptual de la interfaz desktop. Barra superior con el nombre EULER · SIMULATION LAB. A la izquierda, la lista de presets. En el centro, el viewport 3D con un overlay de estado (60 FPS · 120 Hz · SIMULATING). A la derecha, el inspector con sliders (gravedad, time scale, iteraciones, substeps, rigidez, fricción, masa) y un toggle de wireframe. Abajo, controles de reproducción (step back, pause, step forward, reset) y una línea de tiempo.

### Funcionalidades de la interfaz

| Área | Funcionalidad |
|---|---|
| Scene explorer | Seleccionar presets y cargar escenas |
| Inspector | Modificar propiedades físicas en tiempo real |
| Viewport | Cámara orbital, zoom y selección de objetos |
| Simulation controls | Play, pause, reset, slow motion y step |
| Object editor | Crear cuerpos y aplicar fuerzas manualmente |
| Debug renderer | Normales, AABB, contactos, vectores y restricciones |
| Telemetry | Energía cinética, potencial, momento y tiempos de ejecución |
| Recording | Guardar y reproducir simulaciones, en V2 |

Una funcionalidad especialmente interesante sería poder agarrar cualquier objeto con el mouse mediante una restricción temporal y moverlo físicamente dentro de la escena.

## 11. Scientific Debugger

En lugar de limitarse a mostrar FPS, el motor debería permitir entender qué está ocurriendo físicamente.

Panel de ejemplo (datos ilustrativos, no benchmarks reales):

| Métrica | Valor |
|---|---:|
| Total energy | 48,32 J (inicial 48,50 J) |
| Energy drift | −0,37 % |
| Bodies | 128 |
| Contacts | 342 |
| Physics tick | 1,82 ms |

Junto al panel, un gráfico de energía cinética, potencial y total en función del tiempo.

Las métricas principales serían energía, momento, error de las restricciones, penetración residual, cantidad de contactos, tiempo por solver y divergencia del campo de velocidades para fluidos.

Esto le daría al proyecto un valor científico adicional: no solamente ver una simulación atractiva, sino evaluar si los resultados tienen sentido físico.

## 12. Public Engine API

La API debe permitir construir escenas programáticamente sin depender de la interfaz visual.

Ejemplo de cómo debería verse su uso al finalizar el MVP:

```rust
fn main() {
    let mut world = World::new(WorldConfig {
        gravity: Vec3::new(0.0, -9.81, 0.0),
        timestep: 1.0 / 120.0,
        substeps: 2,
        solver_iterations: 8,
        ..Default::default()
    });

    world.spawn(
        RigidBodyBuilder::sphere(0.5)
            .mass(4.0)
            .position(Vec3::new(0.0, 5.0, 0.0))
            .restitution(0.6)
            .build()
    );

    world.spawn_cloth(
        ClothBuilder::grid(40, 40)
            .size(6.0, 6.0)
            .position(Vec3::new(0.0, 2.0, 0.0))
            .pin_corners()
            .build()
    );

    Sandbox::new(world).run();
}
```

### Scene serialization

Las escenas también podrán representarse mediante JSON para compartirlas o modificarlas sin recompilar.

```json
{
  "version": 1,
  "name": "Gravity Net",
  "world": {
    "gravity": [0, -9.81, 0],
    "timestep": 0.008333333,
    "substeps": 2,
    "solverIterations": 8
  },
  "entities": [
    {
      "type": "cloth",
      "resolution": [40, 40],
      "size": [6, 6],
      "position": [0, 2, 0],
      "pins": "corners"
    },
    {
      "type": "rigidBody",
      "shape": "sphere",
      "radius": 0.5,
      "mass": 4,
      "position": [0, 5, 0]
    }
  ]
}
```

## 13. Testing & Physical Validation

La otra IA no debería considerar que una simulación funciona solamente porque se ve bien.

| Test | Validación |
|---|---|
| Free fall | Comparar con la solución analítica |
| Elastic collision | Conservación de energía y momento |
| Inelastic collision | Pérdida energética esperada |
| Angular dynamics | Rotación libre sin torque externo |
| Pendulum | Comparar período para ángulos pequeños |
| Static equilibrium | Cuerpos apilados sin vibraciones excesivas |
| Cloth equilibrium | Peso soportado por puntos de anclaje |
| Cloth coupling | Reacción sobre los cuerpos en contacto |
| Fluid projection | Reducción de la divergencia |
| Determinism | Mismo seed, configuración y plataforma, mismo resultado |

Todos los algoritmos físicos deben tener tests headless, incluso antes de que exista una interfaz para visualizarlos.

## 14. Performance Requirements

Estos serían objetivos iniciales de rendimiento, no garantías.

| Escena | Objetivo |
|---|---|
| Rigid bodies | 1.000 cuerpos |
| Cloth mesh | 80 × 80 vértices |
| 2D fluid grid | 256 × 256 celdas |
| Rendering | 60 FPS |

*Objetivos individuales para escenas de prueba en desktop, sujetos a benchmarks y hardware de referencia.*

Estrategia de optimización: empezar por CPU, utilizar estructuras de datos contiguas, evitar allocations durante cada tick, implementar spatial partitioning y, finalmente, trasladar a compute shaders las operaciones masivamente paralelizables.

## 15. Development Roadmap

**Phase 0 — Mathematical Foundation**

Vectores, transformaciones, cuaterniones, integradores, world state, timestep fijo y tests analíticos.

**Phase 1 — Rigid Body Engine**

Esferas, cajas, planos, detección de colisiones, rotación, restitución, fricción y contact solver.

**Phase 2 — Visual Sandbox**

Renderer wgpu, cámara orbital, iluminación, inspector, debug rendering y selección de objetos.

**Phase 3 — Constraint System**

Implementación de XPBD, resortes, restricciones de distancia, péndulos y anclajes.

**Phase 4 — Cloth Dynamics**

Mallas deformables, restricciones estructurales, bending, shear y colisiones contra cuerpos rígidos. **MVP completo.**

**Phase 5 — Advanced Interactions**

Acoplamiento bidireccional completo, tearing, self-collision, soft bodies y continuous collision detection.

**Phase 6 — Eulerian Physics**

MAC Grid, advection, pressure solver, fluid-solid coupling y extensión a 3D.

**Phase 7 — GPU Acceleration**

Compute shaders, paralelización, escenas masivas y exploración de WebAssembly.

## 16. Instrucciones para la IA desarrolladora

Este sería el prompt inicial que acompañaría al spec:

```text
You are implementing Project Euler, a general-purpose interactive computational physics engine written in Rust.

The goal is to build a physically meaningful, extensible simulation engine from scratch, accompanied by an interactive 3D scientific sandbox.

Follow the provided technical specification.

**Core architectural principles:**

- Do not use existing physics engines such as Rapier, Bullet, PhysX or Box2D.
- Use Rust, wgpu, WGSL, glam, egui and winit.
- Keep physics, rendering, UI and scene management strictly decoupled.
- Use SI units and a right-handed, Y-up coordinate system.
- Use a fixed simulation timestep independent of rendering.
- Start with a single-threaded CPU implementation.
- Use semi-implicit Euler as the initial integrator.
- Use XPBD for positional constraints and document how contact response and velocity-level friction and restitution are integrated.
- Preserve the ability to extend the engine with Eulerian grid-based simulation.
- Do not simulate physical behavior through hardcoded animations or preset-specific logic.

**Development methodology:**

1. Implement one subsystem at a time.
2. Document its mathematical foundations.
3. Write headless physical validation tests.
4. Expose functionality through the public engine API.
5. Build a visual demonstration using that API.
6. Benchmark and document numerical limitations.

Prioritize correctness, numerical stability, simplicity and modularity over premature optimization.

Start by scaffolding the Cargo workspace, implementing the simulation world, basic rigid body representation and semi-implicit Euler integration. Then implement a minimal visual scene containing falling spheres and a static ground plane.

Do not implement advanced features until the foundational simulation passes its physical validation tests.
```

## 17. Referencias técnicas

| Recurso | Utilidad |
|---|---|
| [Integration Basics](https://gafferongames.com/post/integration_basics/) | Integradores numéricos |
| [Fix Your Timestep](https://gafferongames.com/post/fix_your_timestep/) | Simulation loop |
| [XPBD — Macklin & Müller](https://mmacklin.com/xpbd.pdf) | Solver de restricciones |
| [Detailed Rigid Body Simulation with XPBD](https://diglib.eg.org/bitstream/handle/10.1111/cgf14105/v39i8pp101-112.pdf) | Dinámica de cuerpos rígidos |
| [Fluids on a Grid](https://courses.physics.illinois.edu/cs418/fa2026/text/grid-fluids.html) | Física euleriana |
| [Variational Fluid-Solid Coupling](https://www.cs.ubc.ca/~rbridson/docs/batty-siggraph2007-variationalcoupling.pdf) | Interacción fluido-sólido |
| [Learn wgpu](https://sotrh.github.io/learn-wgpu/) | Renderizado en Rust |

---

## 18. Mi visión del proyecto a largo plazo

No intentaría competir con otros motores físicos tradicionales. Haría que su diferencial sea la **experimentación con física computacional**.

Imaginate poder abrir el programa y:

- Cambiar las leyes físicas de un universo.
- Comparar dos métodos numéricos simultáneamente.
- Visualizar las fuerzas invisibles que actúan sobre un sistema.
- Observar fenómenos emergentes y comportamiento caótico.
- Diseñar tus propios experimentos y compartirlos como archivos JSON.

Incluso podría terminar convirtiéndose en una herramienta educativa open source, además de un proyecto técnicamente interesante para tu portfolio.

**El primer objetivo concreto sería Gravity Net:** una esfera pesada que cae sobre una tela suspendida, la deforma, rebota y eventualmente la rompe. Esa sola escena involucra suficientes desafíos matemáticos, físicos y gráficos como para justificar buena parte de la arquitectura.

Las decisiones de Rust, 3D desktop, XPBD y el enfoque híbrido son propuestas mías, todavía no decisiones confirmadas por vos. Si tu intención original era desarrollar un motor estrictamente euleriano desde el comienzo, habría que modificar el orden de implementación.
