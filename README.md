Simulador 3D de Manipulador Robótico (3 GDL)

Aplicación web interactiva para la simulación cinemática, dinámica y de control en tiempo real de un manipulador espacial RRR de 3 grados de libertad (cintura, hombro y codo), desarrollada desde cero sin librerías externas de física ni motores 3D.

🔗 **[Abrir demo interactiva](https://github.com/TDYael25/RRR-Dynamics)**


---

## Características principales

* **Configuración física parametrizable:** Ajuste en vivo de longitudes de eslabones ($L_1, L_2, L_3$), masas, inercias (cálculo automático de barra delgada o manual), fricción viscosa, gravedad y postura inicial $q(0)$.
* **Motor cinemático y dinámico propio:** Cinemática directa, cinemática inversa analítica con acotamiento al espacio de trabajo, Jacobiano lineal $J_v(q)$ y dinámica de Euler-Lagrange integrada con **Runge-Kutta de 4.º orden (RK4)** a pasos fijos de $2\text{ ms}$ ($500\text{ Hz}$).
* **Comparativa de controladores:** Cambio instantáneo entre lazo abierto y tres esquemas en lazo cerrado (**PID con anti-windup**, **Par Calculado / CTC** y **Control PD+**) con límites configurables de saturación de torque ($\tau_{\max}$) y velocidad articular ($\dot{q}_{\max}$).
* **Pruebas de rechazo a perturbaciones:** Inyección de un pulso de impacto tipo medio seno sobre cualquier eslabón (1, 2 o 3) y dirección cartesiana ($\pm X, \pm Y, \pm Z$), con visualización del vector de fuerza en 3D y sombreado de la ventana de impacto en las gráficas.
* **Planificador de trayectorias 2D y 3D:**
  * *Curvas planas* (círculo, cuadrado, figura en 8, triángulo y línea recta) orientables en planos XY, XZ, YZ o inclinados.
  * *Curvas espaciales* (hélice 3D, silla de montar, Lissajous 3D y arco punto a punto).
  * Interpolación suave por *splines* cúbicos con escalamiento temporal polinomial de 5.º orden y restricción automática de velocidad máxima ($v_{\max}$).
* **Visualización 3D y telemetría en tiempo real:** Renderizado propio en **WebGL2 (GLSL)** acompañado de gráficas duales de seguimiento cartesiano, error $\|\mathbf{p}_d - \mathbf{p}\|$ (actual, RMSE y pico), torques articulares y balance de energía mecánica ($K, U, E$), además de una pestaña **Math** con matrices $J_v$, $M(q)$ y $C(q,\dot{q})$ en vivo.

---

## Modelo matemático y leyes de control

La dinámica del manipulador se modela mediante la formulación de Euler-Lagrange:

$$M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + B\dot{q} = \tau + \tau_{\text{imp}}$$

### Estrategias de control implementadas

| Modo | Ley de control |
| :--- | :--- |
| **Lazo abierto (Feedforward)** | $\tau = M(q_d)\ddot{q}_d + C(q_d,\dot{q}_d)\dot{q}_d + G(q_d)$ |
| **PID (con anti-windup)** | $\tau = K_p e + K_i \int e\,dt + K_d \dot{e}$ |
| **Par Calculado (CTC)** | $\tau = M(q)\left(\ddot{q}_d + K_d \dot{e} + K_p e\right) + C(q,\dot{q})\dot{q} + G(q) + B\dot{q}$ |
| **Control PD+** | $\tau = K_p e + K_v \dot{e} + M(q)\ddot{q}_d + C(q,\dot{q})\dot{q}_d + G(q) + B\dot{q}_d$ |

donde $e = q_d - q$ y $\dot{e} = \dot{q}_d - \dot{q}$.

### Perturbación por impacto externo

Durante la ventana $[t_0,\, t_0 + \Delta t]$, se aplica una fuerza externa:

$$F(t) = F_{\text{peak}} \sin\!\left(\frac{\pi (t - t_0)}{\Delta t}\right)$$

mapeada al espacio articular mediante la transpuesta del Jacobiano del eslabón impactado: $\tau_{\text{imp}} = J_{\text{link}}^T(q)\,F(t)$.

---

## Controles de visualización 3D

* **Clic izquierdo + arrastrar:** Orbitar cámara.
* **Clic derecho (o `Shift` + arrastrar):** Desplazar vista (*pan*).
* **Rueda del ratón:** Acercar / alejar (*zoom*).
* **Vistas rápidas:** `3D Iso`, `Top XY`, `Front XZ` y `Side YZ`.

---

## Tecnologías utilizadas

* **JavaScript (ES6+):** Física, cinemática, integrador RK4, controladores y planificador de trayectorias.
* **WebGL2 y GLSL:** Motor gráfico 3D con iluminación direccional y mallas generadas proceduralmente.
* **HTML5 Canvas 2D:** Gráficas de telemetría de alta resolución con ejes dinámicos.
* **Tailwind CSS:** Interfaz adaptable de consola de control y visualización.

## Ejecución local

El proyecto es completamente autónomo y no requiere compilación ni servidor backend:

1. Clona o descarga el repositorio.
2. Abre el archivo `index.html` en cualquier navegador moderno con soporte para WebGL2.

---

## Autor

**Amilcar Yael Montalvo Alvarado**  
Estudiante de Ingeniería Mecatrónica — Universidad Autónoma de Yucatán (UADY)
