# Control de posición del eje Y de una impresora 3D (Bambu Lab A1)

**Trabajo Final Integrador – Sistemas de Control I – FCEFyN, UNC**
Alumnos: Sanchez Oliveto, Juan Cruz (45083248) – Rojas, Facundo (44629222)
Profesores: Agüero, Adrián – Pedroni, Juan Pablo
Archivo final: `Apellido1-Apellido2.TFI.SCI<AÑO>.pdf` (año pendiente de consultar)


> Borrador de trabajo (**versión con motor real Portescap 25GST2R82-216P**). Las figuras 1–13 de `figuras/` y la
> simulación salen de `octave/run_all.m` (ver `octave/salida_run_all.txt`); los cálculos analíticos (Routh, raíces
> exactas con La, τm) están hechos aparte y coinciden con la salida de Octave. El script único del Anexo
> (`octave/tfi_eje_y.m`) reproduce los mismos números.
---

## Índice
1. Introducción
2. Definición del problema
3. Análisis de la planta
4. Especificaciones de diseño
5. Diseño del controlador
6. Simulación y verificación
7. Robustez ante cambio de masa y perturbaciones
8. Conclusiones
9. Bibliografía

Anexo A: código Octave y salida de la simulación

---

## 1. Introducción

En una impresora 3D "de cama móvil" como la Bambu Lab A1, el eje Y no mueve el cabezal sino la
cama completa (placa calefactora + chapa PEI + carro), de adelante hacia atrás. Es la masa móvil más grande de la máquina y se mueve con aceleraciones de hasta 10 m/s² y velocidades de hasta 500 mm/s (ficha del fabricante).

Si la cama se pasa de la posición pedida o vibra al frenar, el error queda "impreso" en la pieza: ondas en las paredes (*ringing*), esquinas redondeadas, desplazamientos de capa. Por eso el objetivo del control es que la cama siga la referencia **rápido, sin sobrepaso y con un error de seguimiento chico**.

Lo que hicimos fue modelar el eje completo (motor, polea, correa y cama), analizar la planta a lazo abierto y fijar especificaciones pensando en la calidad de impresión. A partir de ahí vimos que un proporcional solo no alcanza, y terminamos diseñando un **PD por cancelación de polos**. Además estudiamos lo que pasa fuera del modelo lineal ideal: la **acción de control con la saturación real del driver**, las **no linealidades** (saturación y fricción seca), qué pasa cuando cambia la masa de la cama al sumarse la pieza impresa (**robustez ante el cambio de masa**) y cómo responde el sistema ante una **perturbación brusca**.

## 2. Definición del problema

### 2.1 Principio de funcionamiento
El actuador que tomamos es un servomotor de CC con escobillas (Portescap 25GST2R82-216P.1, ver 2.4). En su eje va una polea GT2 de 20 dientes, que arrastra la correa dentada cerrada fijada al carro de la cama; el carro, a su vez, se desliza sobre las guías lineales. Cada vuelta del motor mueve la cama 20 × 2 mm = 40 mm, así que el radio equivalente es r = 40 mm / 2π = 6,366 mm. (La A1 real trae un NEMA 17 en lazo abierto; acá lo reemplazamos por un servo de CC realimentado, ver 2.3 y 2.4.)

![Referencia del sistema polea–correa–cama: motor, polea y correa sobre guías lineales (vista real, Creality Ender 3).](../figuras/ender3_BED.png)

![Esquema tridimensional del sistema polea–correa–cama: motor, poleas, correa y cama móvil.](../figuras/ender3_bed_render.png)

![Bambu Lab A1: impresora de cama móvil utilizada como referencia del eje Y.](../figuras/BambulabA1_FRONT.jpg)


### 2.2 Variable controlada

La variable que controlamos es la **posición lineal de la cama**, $x(t)$ [m], dentro de los 256 mm de recorrido útil de la A1. Controlamos posición y no velocidad porque imprimir es básicamente un problema geométrico: lo que define la pieza es dónde está la boquilla respecto del objeto en cada instante. Y la referencia que genera el firmware es justo eso, una sucesión de posiciones (G-code → perfil trapezoidal). La velocidad y la aceleración salen de derivar esa referencia, y recién ahí aparecen las especificaciones de la sección 4.

### 2.3 Medición: sensor y acondicionador (supuesto)

**La máquina real.** La A1 no tiene forma de saber dónde quedó la cama: el firmware cuenta los pasos que mandó al driver y da por hecho que el motor los cumplió todos (lazo abierto). La prueba está en su falla típica, el *layer shift*: si la boquilla engancha la pieza o la correa patina, se pierden pasos y la impresora sigue imprimiendo en la posición equivocada, porque nada le informa el error [1]. Para este trabajo suponemos lo contrario: cerramos el lazo con un **encoder incremental en el eje del motor** y controlamos contra lo que el sensor realmente mide.

**El factor que ordena todo: una vuelta = 40 mm.** Antes de comparar resoluciones hay que fijar cuánto avanza la cama por vuelta de motor. La polea es GT2 de 20 dientes con paso de 2 mm, así que en una vuelta la correa, y con ella la cama, avanza

$$20\ \text{dientes} \times 2\ \frac{\text{mm}}{\text{diente}} = 40\ \text{mm por vuelta de motor}$$

Ese es el único puente entre el mundo angular (pasos, pulsos) y el lineal (mm); lo demás son divisiones.

**Lado motor: acá no hay pasos.** Con un servo de CC no existe eso de que «la resolución es el paso»: la posición la fija el lazo y lo único que limita es el sensor. Solo a modo de comparación, la A1 real (NEMA 17, 200 pasos/vuelta, micropaso 1/16) ordena 3200 posiciones por vuelta, o sea 40 mm / 3200 = 12,5 µm por micropaso.


**Lado sensor: de pulsos a micrómetros.** El encoder elegido entrega 1000 pulsos por vuelta en cada canal. La decodificación en cuadratura (×4) cuenta los cuatro flancos de cada período (subida y bajada de A, subida y bajada de B) y, de paso, informa el sentido de giro:

$$\frac{40\ \text{mm}}{1000 \times 4} = \frac{40\ \text{mm}}{4000} = 0{,}01\ \text{mm} = 10\ \mu\text{m por cuenta}$$

| Cadena | Unidades por vuelta | Avance por unidad | Qué representa |
|---|---|---|---|
| A1 real (paso a paso a 1/16) | 3200 micropasos | 12,5 µm | referencia: lo que ordena la máquina original |
| Encoder ×4 (1000 P/R) | 4000 cuentas | 10 µm | lo que el sensor **mide** |

Medir (10 µm) es incluso más fino que la consigna de la máquina original (12,5 µm), así que el encoder no limita el desempeño. Además, 10 µm es 50 veces menor que el error de seguimiento especificado (0,5 mm), por eso la cuantización se puede despreciar en el modelo continuo.

**¿Y a la velocidad máxima?** A 500 mm/s el motor da $500/40 = 12{,}5$ rev/s. Cada canal entrega $12{,}5 \times 1000 = 12{,}5$ kHz, ocho veces por debajo de los 100 kHz que admite el Omron E6B2-CWZ6C [2], y el decodificador ×4 debe contar 50 000 cuentas/s, algo que un contador por hardware resuelve sin problema. La resolución elegida es implementable, no solo fina.

**Acondicionador.** La salida del encoder es NPN a colector abierto: sabe llevar a masa, pero no a positivo. Por eso a las señales A/B las completamos con resistencias de *pull-up*, las limpiamos con un Schmitt trigger (un 74HC14 alcanza, o un optoacoplador si queremos aislar) y recién ahí las mandamos al decodificador de cuadratura, que devuelve la posición como un número. En el modelo continuo todo ese bloque lo resumimos en una ganancia unitaria **Ks = 1** (posición medida = posición real, en metros).

**Limitaciones del supuesto.**
- **Cuantización de 10 µm**: se desprecia en el modelo; se comenta en las conclusiones.
- **El encoder ve el motor, no la cama**: si la correa se estira o tiene juego, el sensor no lo detecta. Es coherente con el modelo que usamos, que ya supone correa rígida y sin juego, pero conviene aclararlo: un encoder lineal magnético montado sobre la cama (el AS5311, por ejemplo: 0,488 µm de resolución y pocos µm de exactitud según la cinta) mediría directamente la variable controlada, a costa de una instalación mucho más delicada [3].
- **Montaje**: el 25GST2R82 de la hoja de datos [8] tiene un solo eje de salida, así que el encoder lo pusimos del lado de la polea (o se pide la ejecución con encoder integrado). El catálogo lista para esta serie el encoder magnetorresistivo MR2, de hasta 512 líneas por vuelta [10]: con ×4 son 2048 cuentas por vuelta, 19,5 µm por cuenta, todavía 25 veces menor que 0,5 mm. Igual elegimos el **Omron externo (10 µm)**, y el motivo es práctico: una cuenta del MR2 son 19,5 µm, pero el PD solo es lineal hasta escalones de 12,4 µm (6.1), así que con el MR2 ningún escalón medible cae en zona lineal y no podríamos verificar el diseño con la respuesta al escalón. Con el Omron, en cambio, el escalón más chico posible (una cuenta, 10 µm) sí queda en zona lineal.

### 2.4 Actuador
Usamos un driver alimentado con **24 V** y el servomotor de CC con escobillas **Portescap 25GST2R82-216P.1** (Ø25 mm, 24 V nominal, rotor sin hierro; hoja de datos [8]). La elección del motor de CC se justifica así: como el lazo es cerrado (sensor de 2.3), el motor de CC es el actuador natural, sin necesidad de tratar un paso a paso como un motor de CC equivalente; todos los parámetros del modelo salen de un motor que existe. La salida del controlador es la tensión aplicada Va(t), limitada a ±24 V (suponemos un driver de tensión, sin lazo de corriente). El motor también tiene sus propios límites: corriente continua máxima 1,45 A, par continuo máximo 30 mN·m y corriente de bloqueo 24 V / 3,3 Ω = 7,27 A (par de bloqueo 160 mN·m); los chequeamos en 4.1.


### 2.5 Variables del sistema

| Símbolo | Variable | Unidad |
|---|---|---|
| r(t) | Posición de referencia de la cama | m |
| x(t) | Posición de la cama (salida) | m |
| xm(t) | Posición medida por el sensor | m |
| e(t) | Error de posición r − xm | m |
| Va(t) | Tensión aplicada al motor (acción de control) | V |
| i(t) | Corriente del motor | A |
| Tm(t) | Torque del motor | N·m |
| θ(t), ω(t) | Posición y velocidad angular del eje | rad, rad/s |
| v(t) | Velocidad de la cama | m/s |
| Fd(t) | Fuerza de perturbación sobre la cama | N |

### 2.6 Perturbaciones
- Cambio de la masa móvil: la pieza impresa (hasta unos cientos de gramos) y la chapa que se saca/pone.
- Golpes sobre la cama: la boquilla engancha una pieza levantada (*warping*), tirón del cable de la cama.
- Fricción de las guías y de la correa (parte viscosa, en el modelo; parte seca, como no linealidad).

### 2.7 No linealidades
- **Saturación del driver**: la tensión no puede superar ±24 V (se simula, sección 6.4).
- **Fricción seca (Coulomb)** en guías: fuerza ≈ constante opuesta al movimiento, Fc ≈ 2 N, estimación propia (se simula en 6.4 y su efecto se discute como limitación).
- **Motor de CC con escobillas**: fricción de cojinetes y escobillas (par TF = 1,54 mN·m, equivale a ≈ 0,24 N en la cama), límite de corriente continua (1,45 A) y de par continuo (30 mN·m). La conmutación por segmentos del rotor se desprecia.
- **Elasticidad y juego de la correa**: la correa se estira (resorte) → resonancia; se desprecia (correa rígida).
- **Cuantización del sensor** (10 µm).

### 2.8 Niveles de las señales
| Señal | Rango |
|---|---|
| Referencia r(t) | 0 a 0,256 m (la genera el firmware, perfil trapezoidal) |
| Salida medida xm(t) | 0 a 0,256 m (contador del encoder, 10 µm/cuenta) |
| Acción de control Va(t) | −24 V a +24 V |

## 3. Análisis de la planta

### 3.1 Parámetros
| Parámetro | Valor | Origen |
|---|---|---|
| Masa móvil m | 1,0 kg | Placa de aluminio 256×256×3 mm (≈0,53 kg) + chapa PEI de acero 0,5 mm (≈0,26 kg) + carro, rodamientos, imanes (≈0,2 kg). Valor nominal adoptado |
| Radio de polea r | 6,366 mm | GT2 de 20 dientes, paso 2 mm |
| Inercia del rotor Jm | 1,0·10⁻⁶ kg·m² | Hoja de datos 25GST2R82-216P.1: 10 g·cm² [8] |
| Inercia de la polea Jp | 0,3·10⁻⁶ kg·m² | Cilindro de aluminio |
| Constante de torque Kt | 0,022 N·m/A | Hoja de datos: kM = 22 mN·m/A [8] |
| Constante de fem Ke | 0,022 V·s/rad | Hoja de datos: kE = 2,30 mV/rpm = 0,02196 V·s/rad [8]; coincide con Kt, como corresponde en SI |
| Resistencia Ra | 3,3 Ω | Hoja de datos [8] |
| Inductancia La | 0,10 mH | Hoja de datos [8]; se verifica en la sección 3.3 |
| Fricción viscosa equivalente B | 1,82·10⁻⁴ N·m·s/rad | bc = 4,5 N·s/m en la cama, reflejada al eje como bc·r². Estimación propia, no sale de la hoja de datos; su sensibilidad se analiza en 3.3. |
| Fricción del motor TF | 1,54 mN·m | Hoja de datos [8] |
| Límites del motor | 1,45 A y 30 mN·m continuos; 160 mN·m de bloqueo (7,27 A a 24 V) | Hoja de datos [8] |
| Tensión del driver | 24 V | Fuente de la A1; coincide con la tensión nominal del motor |

> **Nota sobre el motor.** Todos los parámetros eléctricos y mecánicos del motor salen de la hoja de datos del fabricante [8] (columna 216P, 24 V); no se ajusta ningún valor para obtener un resultado. Control cruzado con la propia hoja: la constante de tiempo mecánica del rotor solo, Ra·Jm/(Kt·Ke) = 3,3 × 1,0·10⁻⁶ / (0,022)² = 6,8 ms, coincide con el valor publicado (τm = 6,8 ms), y kE y kM coinciden entre sí. Lo único que no viene de la hoja es la carga (m, r, Jp, B), que es estimación nuestra.

Inercia equivalente vista desde el motor: Jeq = Jm + Jp + m·r² = 4,18·10⁻⁵ kg·m² (el 97 % es la cama: domina la carga).


### 3.2 Ecuaciones diferenciales del modelo

Para armar el modelo partimos de dos leyes físicas (Kirchhoff en el circuito de armadura y Newton en rotación) y de dos constantes, $K_t$ y $K_e$, que hacen de puente entre lo eléctrico y lo mecánico. Modelamos el motor de CC como controlado por armadura, con el eje acoplado a la cama por la polea y la correa.

**Subsistema eléctrico: Kirchhoff y Faraday.** El bobinado es un circuito con resistencia $R_a$ e inductancia $L_a$. Al girar, el rotor actúa como generador y produce una fuerza contraelectromotriz $e$ que se opone a la tensión aplicada. Con campo constante (imán permanente), el flujo concatenado cambia al ritmo de $d\theta/dt$, así que por la ley de Faraday $e$ resulta proporcional a la **velocidad angular**, no a la aceleración:

$$e(t) = K_e\,\omega(t)$$

Kirchhoff en la armadura:

$$V_a(t) = R_a\,i(t) + L_a\,\frac{di(t)}{dt} + K_e\,\omega(t)$$

La corriente queda determinada por la tensión neta, $V_a - K_e\,\omega$.

**Conversión de corriente a torque: fuerza de Lorentz.** Un conductor con corriente $i$ dentro de un campo magnético $\mathcal{B}$ sufre una fuerza de Lorentz $f = \mathcal{B}\,i\,l$. Esa fuerza actúa a cierta distancia del eje, así que genera un torque, y como el bobinado tiene $n$ espiras, el torque total es proporcional a $i$. Campo, geometría y número de espiras no cambian nunca, así que todo eso lo agrupamos en una única constante:

$$T_m(t) = K_t\,i(t)$$

En unidades SI, $K_t = K_e$: el mismo imán que entrega torque cuando entra corriente entrega la fem cuando el rotor gira.

**Subsistema mecánico: dos cuerpos.** Acá lo que hicimos fue aislar cada cuerpo y dibujar solo las fuerzas y torques que actúan sobre él. La fuerza $F$ de la correa aparece en los dos diagramas con signos opuestos (acción y reacción): empuja a la cama y, a la vez, frena al rotor.

![Diagramas de cuerpo libre del rotor con polea y de la cama, con el esquema del sistema completo arriba.](../figuras/DiagramasDeCuerpos.svg)

El dibujo plantea el mismo balance con otra notación. Sobre el rotor escribe $\sum\tau = J\,\alpha$ con tres torques: el del motor, el de la correa y el rozamiento del eje; en la última línea escribe el de la correa como $T_c\,r$, con $T_c$ la tensión de la correa (ese es el $r\,F$ de abajo, y el rozamiento es el $b_m\,\omega$). Sobre la cama escribe $\sum F = m_c\,\ddot{x}$, con $F_c$ la fuerza de la correa, $F_{fn}$ la fricción contra las guías y $F_p$ la perturbación externa; en nuestro texto esas tres son $F$, $b_c\,\dot{x}$ (más la parte seca, que sumamos en la simulación) y $F_d$, y $m_c$ es la masa $m$.

Sobre el rotor y la polea, con $\alpha = d\omega/dt$:

$$J_{rot}\,\alpha(t) = T_m(t) - b_m\,\omega(t) - r\,F(t)$$

donde $J_{rot} = J_m + J_p$ suma la inercia del rotor y la de la polea, $b_m\,\omega$ es la fricción viscosa de los rodamientos del eje, y $r\,F$ el torque que la correa le devuelve al rotor: la cama tira de la correa con una fuerza $F$, tangencial a la polea y a distancia $r$ del eje.

Sobre la cama, que es traslación pura:

$$m\,\ddot{x}(t) = F(t) - b_c\,\dot{x}(t) - F_d(t)$$

con $b_c$ la fricción viscosa de la cama contra sus guías y $F_d(t)$ una fuerza externa de perturbación.

**Vínculo cinemático y reducción al eje.** Con correa inextensible, la cama avanza lo que la polea desenrolla:

$$x(t) = r\,\theta(t), \qquad \dot{x}(t) = r\,\omega(t), \qquad \ddot{x}(t) = r\,\alpha(t)$$

De la ecuación de la cama, la fuerza que transmite la correa es $F = m\,r\,\alpha + b_c\,r\,\omega + F_d$. Sustituyendo en la del rotor:

$$\begin{aligned}
J_{rot}\,\alpha &= T_m - b_m\,\omega - r\,(m\,r\,\alpha + b_c\,r\,\omega + F_d) \\
(J_{rot} + m\,r^2)\,\alpha + (b_m + b_c\,r^2)\,\omega &= T_m - r\,F_d
\end{aligned}$$

Si lo miramos desde el eje, la masa de la cama «pesa» $m\,r^2$ y su fricción $b_c\,r^2$: un factor $r$ convierte fuerza en torque y el otro convierte velocidad lineal en angular. Las agrupamos en dos constantes:

$$J_{eq} = J_{rot} + m\,r^2 = J_m + J_p + m\,r^2, \qquad B = b_m + b_c\,r^2$$

y el balance mecánico queda en su forma compacta, con la perturbación como entrada aparte:

$$J_{eq}\,\frac{d\omega(t)}{dt} + B\,\omega(t) = T_m(t) - r\,F_d(t)$$

De acá en adelante la cama deja de aparecer como un bloque separado: queda adentro de $J_{eq}$ y de $B$. En la estimación numérica de la sección 3.1 le asignamos toda la fricción viscosa a la cama ($b_c = 4{,}5\;\mathrm{N\cdot s/m}$, $b_m \approx 0$), porque la de los rodamientos del eje, comparada con eso, resulta mucho menor.

### 3.3 Transformada de Laplace y función de transferencia

**Modelo completo (tercer orden).** Suponemos condiciones iniciales nulas: derivar, en Laplace, es multiplicar por $s$. Si además tomamos la perturbación nula ($F_d(s) = 0$), las tres relaciones del modelo y el integrador cinemático quedan así:

$$\begin{aligned}
I(s) &= \frac{V_a(s) - K_e\,\Omega(s)}{L_a\,s + R_a} \\
T_m(s) &= K_t\,I(s) \\
\Omega(s) &= \frac{T_m(s)}{J_{eq}\,s + B} \\
\Theta(s) &= \frac{\Omega(s)}{s}
\end{aligned}$$

En el diagrama de bloques interno de la planta la fem $K_e$ se toma de $\Omega$, después del bloque de la inercia y antes del integrador que entrega $\Theta$:

![Diagrama de bloques interno de la planta (modelo completo de tercer orden): $V_a$ entra a la suma, pasa por $1/(L_a s + R_a)$, $K_t$ y $1/(J_{eq} s + B)$ hasta $\Omega$, después el integrador $1/s$, $\Theta$ y el factor $r$ hasta $x$; la fem $K_e$ se realimenta desde $\Omega$ a la suma con signo menos.](../figuras/diagrama_interno_planta.svg)

El lazo interno de $K_e$ encierra a la inercia: el torque depende de la velocidad y la velocidad sale de la inercia, por eso motor y carga no se pueden separar en dos bloques en serie.

**Reducimos el lazo.** Usando la regla $N/(M + N\,H)$: el camino directo es $N/M = K_t/[(L_as + R_a)(J_{eq}s + B)]$ y la realimentación es $H = K_e$. Sustituyendo:

$$\frac{\Omega(s)}{V_a(s)} = \frac{K_t}{(L_a s + R_a)(J_{eq} s + B) + K_t K_e}$$

$$\frac{\Theta(s)}{V_a(s)} = \frac{K_t}{s\left[(L_a s + R_a)(J_{eq} s + B) + K_t K_e\right]}$$

Es una planta de tercer orden.

**Simplificación 1: despreciamos la inductancia ($L_a \approx 0$).** El bloque eléctrico aporta un polo en $s = -R_a/L_a$. La pregunta es si ese polo está lo suficientemente lejos del mecánico como para ignorarlo: si lo está, para cuando la parte mecánica recién está arrancando la corriente ya terminó su transitorio, y el bobinado se puede tratar como una resistencia pura. Con los datos de este motor ($L_a = 0{,}10$ mH, $R_a = 3{,}3\ \Omega$) el polo eléctrico queda en $R_a/L_a = 33\,000\ \mathrm{s^{-1}}$ ($\tau_e = 30\ \mu$s). Lo comprobamos con las raíces exactas del modelo completo, $a_c s^2 + b_c s + c_c = 0$ con $a_c = L_aJ_{eq}$, $b_c = L_aB + R_aJ_{eq}$ y $c_c = R_aB + K_tK_e$, salen reales y muy separadas entre sí:

$$s_1 = -7{,}87\ \mathrm{s^{-1}} \ (\text{mecánico}), \qquad s_2 = -32\,996\ \mathrm{s^{-1}} \ (\text{eléctrico})$$

El polo eléctrico está unas 4200 veces más lejos que el mecánico y 66 veces más lejos que el cruce del lazo cerrado ($K_v = 500\ \mathrm{s^{-1}}$, sección 5), muy por encima del factor de 5 a 10 que suele pedirse. El error que se comete es el atraso de fase del polo descartado en el cruce, $\arctan(500/33\,000) = 0{,}9^\circ$. Se verifica además contra el modelo completo (sección 6.1): con el mismo PD, $t_s$ = 6,88 ms con $L_a$ contra 6,98 ms sin $L_a$ (diferencia de 1,5 %), ambos con $M_p$ = 0 %. Con $L_a = 0$:

$$\frac{\Theta(s)}{V_a(s)} = \frac{K_t}{s\,(R_a J_{eq} s + R_a B + K_t K_e)} = \frac{\dfrac{K_t}{R_a J_{eq}}}{s\,(s + a)}, \qquad a = \frac{R_a B + K_t K_e}{R_a J_{eq}}$$

Baja a segundo orden.

**Simplificación 2 (fricción viscosa): no se desprecia.** Con este motor, el amortiguamiento de la fem ($K_tK_e = 4{,}84\cdot10^{-4}$) es comparable al de la fricción viscosa ($R_aB = 6{,}02\cdot10^{-4}$): $R_aB/K_tK_e = 1{,}24$. Si se descartara $B$, el polo caería de 7,87 a 3,51 s⁻¹ (un 55 % menos), así que $B$ se conserva y la forma del modelo es la misma con el polo completo:

$$a = \frac{R_a B + K_t K_e}{R_a J_{eq}}$$

Consecuencia: como $B$ (o sea $b_c$) es una estimación propia, $a$ y con él $K_v$ dependen de un dato incierto. Con $T_d = 1/a$ y $K_p$ fijos, si la fricción viscosa real fuera $b_c$ = 0, 2 o 9 N·s/m, el polo de la planta sería 3,51, 5,44 o 12,2 s⁻¹ y $K_v$ valdría 1122, 722 o 322 s⁻¹. El $t_s$ casi no se mueve (6,4 a 7,8 ms) y el sobrepaso queda por debajo de 0,8 %, pero el error de rampa de 0,5 mm solo se cumple si $b_c \lesssim$ 6 N·s/m. Por eso $b_c$ se toma como estimación y no como dato: en la máquina real habría que medirlo con un ensayo simple (empujar la cama a velocidad constante y medir la fuerza) y, si diera mayor a 6 N·s/m, recalcular $K_p$ con el mismo procedimiento para volver a $K_v$ = 500 s⁻¹.

**Resultado: la planta del eje Y.** El primer bloque va de tensión a ángulo; el segundo, de ángulo a posición de la cama, y no es más que el factor $r$:

$$G_1(s) = \frac{\Theta(s)}{V_a(s)} = \frac{\dfrac{K_t}{R_a J_{eq}}}{s\,(s + a)}, \qquad G_2(s) = \frac{X(s)}{\Theta(s)} = r$$

En serie, la planta completa es de segundo orden y tipo 1:

$$G(s) = G_2(s)\,G_1(s) = \frac{\dfrac{r\,K_t}{R_a J_{eq}}}{s\,(s + a)} = \frac{K}{s\,(s + a)}$$

Sustituyendo los parámetros nominales de la tabla 3.1 ($R_a = 3{,}3\;\Omega$, $K_t = K_e = 0{,}022$, $J_{eq} = 4{,}18\cdot 10^{-5}\;\mathrm{kg\cdot m^2}$, $B = 1{,}82\cdot 10^{-4}\;\mathrm{N\cdot m\cdot s/rad}$ y $r = 6{,}366\cdot 10^{-3}\;\mathrm{m}$):

$$\frac{r\,K_t}{R_a\,J_{eq}} = \frac{6{,}366\cdot 10^{-3} \times 0{,}022}{3{,}3 \times 4{,}18\cdot 10^{-5}} = 1{,}015\;\left[\frac{\mathrm{m}}{\mathrm{V\cdot s^2}}\right]$$

$$\frac{R_a\,B + K_t\,K_e}{R_a\,J_{eq}} = \frac{3{,}3 \times 1{,}82\cdot 10^{-4} + 0{,}022 \times 0{,}022}{3{,}3 \times 4{,}18\cdot 10^{-5}} = 7{,}87\;\left[\mathrm{s^{-1}}\right]$$

En resumen: $K = 1{,}015$ y $a = 7{,}87\;\mathrm{s^{-1}}$. (El factor $r$ quedó adentro de $K$ porque nuestra salida es la posición de la cama en metros, no el ángulo del eje.)

Así que la función de transferencia nominal de la planta nos queda:

$$G(s) = \frac{X(s)}{V_a(s)} = \frac{1{,}015}{s\,(s + 7{,}87)} \;\left[\frac{\mathrm{m}}{\mathrm{V}}\right]$$

y la ecuación diferencial entrada-salida equivalente es $\ddot{x}(t) + 7{,}87\,\dot{x}(t) = 1{,}015\,V_a(t)$. En palabras: es un sistema lineal y continuo, de **segundo orden** y **tipo 1**. El polo en el origen viene de integrar velocidad para llegar a posición, y el otro polo es real, $s = -7{,}87\;\mathrm{s^{-1}}$, con constante de tiempo de 127 ms repartida casi por igual entre el amortiguamiento electromagnético $K_t K_e$ y la fricción viscosa $R_a B$.

### 3.4 Diagrama de bloques

Si ahora armamos el sistema completo, el diagrama muestra el lazo de control entero: referencia, error, controlador, planta y realimentación del encoder. En la figura siguiente la planta va desarrollada, tal como salió de la sección 3.3, así que se ve el lazo interno de la fem dentro del lazo externo de posición:

![Diagrama de bloques del lazo completo con la planta desarrollada en la sección 3.3.](../figuras/DiagBloques.svg)

El recorrido completo sería: referencia, error, controlador $C$, tensión de armadura, circuito $1/(L_a s + R_a)$, corriente, conversión $K_t$ a torque, inercia con fricción $1/(J_{eq}s + B)$, velocidad, integrador $1/s$ para pasar a posición angular, radio $r$ para pasar a desplazamiento lineal, y realimentación unitaria del encoder. El segundo sumador es el que resta la fem $K_e\Omega$, y ese es el lazo interno.

Para diseñar no hace falta tanto detalle: nos alcanza con la planta reducida a $G(s)$. El mismo lazo, pero con la planta como un único bloque y la saturación del driver dibujada, queda así:

![Diagrama de bloques del lazo cerrado con la planta reducida $G(s)=K/(s(s+a))$ y la saturación del driver explícita: la referencia $r(t)$ menos la medición $x_m(t)$ del encoder ($K_s=1$) da el error $e(t)$, que pasa por el controlador $C(s)$, la saturación de ±24 V y la planta hasta la salida $x(t)$.](../figuras/diagrama_lazo_cerrado.svg)

### 3.5 Estabilidad absoluta (lazo abierto)
Los polos de G(s), calculados con `pole()`, son **s = 0 y s = −7,87**. No hay ninguno en el semiplano derecho; el problema es el polo en el origen, que hace que la planta sola sea **marginalmente estable**: si le aplicamos una tensión constante, la cama no frena en ninguna posición, simplemente avanza a velocidad constante. (Acá no usamos Routh porque no hay ningún parámetro variable para barrer: el polinomio está completamente determinado y los polos se calculan directo. Routh-Hurwitz lo aplicamos en la sección 5.3, sobre el lazo cerrado, donde el filtro derivativo sí es un parámetro de diseño.)

![Fig. 1: Ubicación de los polos de la planta en el plano complejo.](../figuras/fig02_polos_planta.png)

Cada cruz es un polo de la planta a lazo abierto: una está en el origen (el integrador, $s = 0$) y la otra sobre el eje real en $s = -7{,}87$. Que ninguna esté en el semiplano derecho dice que la planta no se autoexcita, pero el polo en el origen la hace marginalmente estable: ante una tensión constante no busca ninguna posición de equilibrio, solo mantiene velocidad.

### 3.6 Respuesta temporal a lazo abierto y verificación del modelo
Si le aplicamos un escalón de 24 V (fig. 2), la velocidad de la cama arranca como un primer orden de τ = 1/7,87 = 127 ms y tiende a una velocidad final K·V/a = 3,1 m/s, mientras la posición crece como una rampa. La aceleración inicial sale K·V = 24,4 m/s².

![Fig. 2: Respuesta a lazo abierto ante un escalón de 24 V.](../figuras/fig01_lazo_abierto_escalon.png)

Son las dos respuestas al *mismo* escalón de 24 V, sin controlador. Arriba está la velocidad $v(t)$, que sube como un primer orden hacia $3{,}1\ \text{m/s}$: la recta vertical punteada marca $\tau = 127\ \text{ms}$, instante en el que la velocidad ya llegó al 63 % de su valor final. Abajo está la posición $x(t)$: como la velocidad tiende a una constante, la posición crece como una rampa con esa misma pendiente, por efecto del integrador de la planta. La figura muestra, en el dominio del tiempo, lo mismo que la figura 1 en el plano complejo: no hay posición de equilibrio a lazo abierto.

Comparación con la A1 real: la velocidad final del modelo (3,1 m/s) es unas 6 veces la de la ficha (500 mm/s). Notamos que ese número **no valida el modelo**, porque depende por completo de $b_c$. Con $b_c = 0$ la misma planta da 6,95 m/s, que coincide con la velocidad en vacío del motor (10 320 rpm → 6,9 m/s en la cama, hoja de datos); es la fricción viscosa supuesta la que la baja a 3,1 m/s. Como $b_c$ es una estimación (3.3), la velocidad final también lo es, no una verificación. La aceleración inicial (24,4 m/s²) sí sale solo de $K$ y $V$: es 2,4 veces los 10 m/s² de la A1, así que el motor tiene margen de aceleración. Las velocidades y aceleraciones reales las limita el firmware (planificador de trayectoria); lo que limita al motor es la corriente (sección 4.1).

### 3.7 Tipo de sistema y polos dominantes
- **Tipo 1** (hay un integrador). Con realimentación unitaria y un controlador sin integrador, el error al escalón va a ser nulo y el de rampa, finito; cuánto vale ese último lo fija el diseño del controlador.
- **Polos: s = 0 y s = −7,87.** El segundo polo **no es rápido** frente a las especificaciones (τ = 127 ms contra un ts pedido de 10 ms): la planta se comporta casi como un doble integrador, y por eso el P no alcanza (sección 5.1).



## 4. Especificaciones de diseño

| Especificación | Valor | Justificación por calidad de impresión |
|---|---|---|
| Sobrepaso Mp | 0 % (tolerado ≤ 1 %) | Si la cama se pasa, queda una marca o una onda en la pared. 1 % de un movimiento de 1 mm = 10 µm, menos que un micropaso (12,5 µm): no se nota en la pieza. |
| Tiempo de establecimiento ts (2 %) | ≤ 10 ms | Una línea de 2 mm a 200 mm/s dura 10 ms: la cama tiene que estar asentada antes de que termine el siguiente segmento corto. |
| Error de seguimiento a 200 mm/s | ≤ 0,5 mm | 200 mm/s es una velocidad de pared típica. Un atraso grande y distinto entre ejes X e Y deforma esquinas y círculos; 0,5 mm ≈ un ancho de línea (0,42 mm). |

Como la planta es tipo 1, el error ante rampa es e = v / Kv, entonces la tercera especificación pide
**Kv ≥ 0,2 / 0,0005 = 400 s⁻¹**.

### 4.1 Realizabilidad
- **Régimen a 200 mm/s:** Va = v·a/K = 0,2 × 7,87 / 1,015 = 1,55 V; si sumamos la fricción seca (≈ 14 mN·m en el eje, 0,65 A) el motor pide unos 3,7 V. Contra 24 V disponibles, está muy por debajo → **realizable**.
- **Aceleración de 10 m/s² (la de la A1):** pide un par Jeq·α = 4,18·10⁻⁵ × (10 / 6,366·10⁻³) = 65,7 mN·m, o sea 3,0 A (3,8 A contando fricciones). Está dentro del par de bloqueo (160 mN·m, 7,27 A) pero es 2 veces el límite continuo del motor (30 mN·m, 1,45 A). Para un movimiento de 20 mm repetido sin pausas, el valor eficaz de corriente da 1,93 A, un 33 % sobre el límite continuo: en uso continuo hay que **verificar la temperatura** (constante térmica del rotor 10 s [8]) o bajar la aceleración. Se toma como **uso intermitente**: la impresora acelera en tramos cortos y entre medio se mueve a velocidad constante o queda quieta, donde el motor solo vence las fricciones (a 200 mm/s son unos 20 mN·m, por debajo de los 30 mN·m continuos), así que el valor eficaz real queda por debajo del caso de 20 mm repetidos sin pausa. Si en uso continuo la temperatura fuera un problema, las alternativas son bajar la aceleración o agregar una reducción.
- Con un escalón de posición la situación cambia: pide tensiones enormes con cualquier controlador de ganancia alta (ver 6.3), y con este motor encima deja a la cama con un transitorio lento después de saturar (ver 6.4). En la impresora real la referencia **nunca es un escalón**: el firmware genera perfiles trapezoidales de velocidad. Por eso verificamos Mp y ts con un escalón chico, dentro de la zona lineal (10 µm, ver 6.1), y los movimientos de verdad los analizamos con el perfil trapezoidal y la saturación incluidos (6.4).

## 5. Diseño del controlador

### 5.1 ¿Alcanza con un P? (lugar de raíces de Kp·G)

Empezamos por lo más simple y separamos el lazo en sus dos partes. La planta es

$$G(s) = \frac{K}{s(s+a)} = \frac{1{,}015}{s\,(s + 7{,}87)}$$

un integrador (sistema tipo 1) en serie con un polo en $-a = -7{,}87\ \mathrm{s^{-1}}$, y el controlador proporcional es $C(s) = K_p$. Con realimentación unitaria, el lazo cerrado queda

$$T(s) = \frac{C(s)G(s)}{1 + C(s)G(s)} = \frac{K K_p}{s^2 + a\,s + K K_p}$$

Comparando con la forma canónica $s^2 + 2\zeta\omega_n s + \omega_n^2$ se leen directamente $\omega_n = \sqrt{K K_p}$ y $2\zeta\omega_n = a$, o sea

$$\zeta = \frac{a}{2\sqrt{K K_p}}, \qquad K_v = \lim_{s\to 0} s\,C(s)G(s) = \frac{K K_p}{a} = \frac{\omega_n^2}{a}$$

El lugar de raíces (fig. 3) es la lectura geométrica de esas fórmulas: los polos parten de $0$ y $-a$, se juntan en el punto de ruptura $s = -a/2 = -3{,}93$ cuando $\zeta = 1$ (es decir, $K_p = a^2/(4K) = 15{,}2\ \mathrm{V/m}$) y, para ganancias mayores, se vuelven complejos sobre la vertical $\mathrm{Re}(s) = -a/2$.

Vayamos requisito por requisito. Para el sobrepaso, $M_p = e^{-\pi\zeta/\sqrt{1-\zeta^2}}$ es nulo solo si $\zeta \ge 1$, lo que impone una cota **superior**:

$$K_p \le \frac{a^2}{4K} = \frac{7{,}87^2}{4 \times 1{,}015} = 15{,}2\ \mathrm{V/m}$$

Para el tiempo de establecimiento, en cambio, $t_s \approx 4/(\zeta\omega_n)$ con $\zeta\omega_n = a/2$ da

$$t_s \approx \frac{4}{a/2} = \frac{8}{a} \approx 1\ \mathrm{s}$$

y acá está lo importante: $K_p$ no aparece en la fórmula. Pedir $t_s \le 10\ \mathrm{ms}$ equivaldría a pedir $a \ge 800\ \mathrm{s^{-1}}$, pero $a$ lo fija la planta. Para cualquier $K_p$ el decaimiento es el mismo $e^{-(a/2)t}$, porque subir la ganancia solo agranda la parte imaginaria de los polos, nunca mueve su parte real. Dicho de otro modo: el requisito de $t_s$ no tiene solución con P, no existe el $K_p$ que lo cumpla (la simulación da 1,48 s para el polo doble).

Queda el error de rampa, $e = v/K_v \le 0{,}5\ \mathrm{mm}$ a $200\ \mathrm{mm/s}$, que sí fija un $K_p$ **mínimo**:

$$K_v \ge \frac{v}{e} = \frac{200}{0{,}5} = 400\ \mathrm{s^{-1}} \quad\Rightarrow\quad K_p \ge \frac{400\,a}{K} = 3101\ \mathrm{V/m}$$

Y las tres condiciones no pueden convivir: el sobrepaso pide $K_p \le 15{,}2$ y el error de rampa pide $K_p \ge 3101$, dos conjuntos disjuntos, mientras que $t_s$ es inalcanzable para todo $K_p$. Con el mejor P ($K_p = 15{,}2\ \mathrm{V/m}$) queda $K_v = 1{,}97\ \mathrm{s^{-1}}$, error de rampa de 102 mm y $t_s = 1{,}48\ \mathrm{s}$; con el $K_p$ que cumple el error ($3101\ \mathrm{V/m}$) queda $\zeta = 0{,}070$ y $M_p = 80\,\%$.

![Fig. 3: Lugar de raíces de Kp·G(s): el P no alcanza para cumplir Mp y ts.](../figuras/fig03_ldr_P.png)

El lugar de raíces muestra dónde van los polos de lazo cerrado a medida que crece $K_p$: parten del origen y de $-7{,}87$, se encuentran en el punto de ruptura $-3{,}93$ y de ahí se separan como polos complejos. El cuadrado rojo marca ese punto de ruptura, que es el mejor P posible sin sobrepaso (polo doble, $\zeta = 1$). Más allá, los polos quedan sobre la vertical $\mathrm{Re}(s) = -a/2$: subir la ganancia solo los aleja en el eje imaginario, nunca en el real, y por eso el $t_s$ no mejora. Las estrellas que marcarían los polos con el $K_p$ que cumple el error de rampa ($K_v = 400$) quedan fuera del encuadre vertical de la figura ($\pm 25$): están en $-3{,}93 \pm j56$, ya muy oscilantes.

**Conclusión del P: ningún $K_p$ cumple las tres especificaciones juntas → hay que agregar un grado de libertad, un cero en el numerador. Ahí entra el PD.**

### 5.2 PD por cancelación del polo en −7,87

El P tiene un problema de fondo que el lugar de raíces de 5.1 deja ver pero no explica. Con $C(s) = K_p$ la ecuación característica del lazo cerrado es

$$s^2 + a\,s + K K_p = 0$$

Comparándola con la forma canónica $s^2 + 2\zeta\omega_n s + \omega_n^2$ sale $\omega_n = \sqrt{K K_p}$ y $2\zeta\omega_n = a$. Como la constante de velocidad es $K_v = \lim_{s\to 0} s\,C(s)G(s) = K K_p/a = \omega_n^2/a$, se puede despejar

$$\zeta = \frac{a}{2\omega_n} = \sqrt{\frac{a}{4K_v}}$$

y ahí está todo el problema: el amortiguamiento depende **solo** de $K_v$. Cualquier intento de bajar el error de rampa (subir $K_v$) baja $\zeta$ y sube el sobrepaso. Con el mínimo $K_v = 400$ que piden las especificaciones queda $\zeta = 0{,}070$ y $M_p \approx 80\,\%$ (5.1). Además, los polos son $-a/2 \pm j\sqrt{\cdots}$, así que su parte real vale $-a/2$ siempre: subir la ganancia no acorta el establecimiento, solo reparte los polos sobre una vertical como nos anticipa el LDR. El $t_s$ ronda $8/a \approx 1\ \text{s}$ (la simulación mide 1,48 s para el polo doble), dos órdenes por encima de los 10 ms pedidos. Un solo parámetro no alcanza para salir de ese compromiso: hace falta un grado de libertad más, y eso es exactamente lo que aporta un cero en el numerador.

Con un PD ideal, $C(s) = K_p(1 + T_d s)$, la característica pasa a ser

$$s^2 + (a + K_p K T_d)\,s + K_p K = 0$$

El término independiente es el mismo que con P, así que $\omega_n$ y $K_v$ no cambian; en cambio el coeficiente de $s$ creció en $K_p K T_d$, o sea que

$$\zeta = \frac{a + K_p K T_d}{2\sqrt{K_p K}}$$

ahora se puede subir $\zeta$ con $T_d$ sin tocar $K_v$. Ese es el rol del cero: agrega amortiguamiento sin resignar error de régimen.

Queda elegir dónde va el cero, y el lugar natural es encima del polo de la planta, $s = -a$, es decir $T_d = 1/a = 127\ \text{ms}$. Entonces $1 + T_d s = (s + a)/a$ y

$$C(s)G(s) = K_p\,\frac{s+a}{a}\cdot\frac{K}{s(s+a)} = \frac{K_p K/a}{s} = \frac{K_v}{s}$$

El polo lento desaparece del lazo abierto, que queda como un integrador puro de ganancia $K_v$, y el lazo cerrado es

$$\frac{K_v}{s + K_v}$$

de primer orden, con un único polo en $-K_v$. La consecuencia es directa: **$M_p = 0\,\%$ por construcción**, porque un sistema de primer orden no tiene sobrepaso. La cancelación es válida solo porque el polo cancelado es estable; cancelar un polo del semiplano derecho dejaría un modo interno que la realimentación no vería, y el sistema sería inestable aunque el lazo cerrado pareciera estable.

Con el lazo de primer orden, la respuesta al escalón es $y(t) = 1 - e^{-K_v t}$, de donde

$$t_s(2\,\%) = \frac{-\ln 0{,}02}{K_v} = \frac{3{,}91}{K_v}, \qquad t_r(10\text{-}90\,\%) = \frac{\ln 9}{K_v} = \frac{2{,}20}{K_v}$$

La especificación $t_s \le 10\ \text{ms}$ (con la aproximación $t_s \approx 4/K_v$) y el error de rampa de 0,5 mm a 200 mm/s ($e = v/K_v$) piden lo mismo: $K_v \ge 400\ \text{s}^{-1}$. Elegimos $K_v = 500\ \text{s}^{-1}$ para tener un 25 % de margen, con lo que $t_s = 7{,}8\ \text{ms}$, $t_r = 4{,}4\ \text{ms}$ y $M_p = 0\,\%$. Vale la pena compararlo con el P a la misma $K_v$: $\zeta = 0{,}063$, $M_p \approx 82\,\%$ y $t_s \approx 1\ \text{s}$; y con el mejor P sin sobrepaso ($K_p = 15{,}2\ \text{V/m}$) el $t_s$ es 1,48 s pero el error de rampa sube a 102 mm. El PD cumple en milisegundos lo que el P solo logra en segundos, y conserva el sobrepaso nulo. De ahí salen las ganancias: $K_p = K_v\,a/K = 500 \times 7{,}87/1{,}015 = 3876\ \text{V/m}$ (3,88 V/mm) y $K_d = K_p T_d = 493$ V·s/m.

Falta el último detalle: un derivador puro no es realizable, porque su ganancia crece sin límite con la frecuencia (es impropio) y amplificaría sin control el ruido del encoder. En la práctica se usa un PD filtrado,

$$C(s) = K_p\,\frac{1 + T_d s}{1 + T_d s/N}$$

donde el filtro acota la ganancia de alta frecuencia en $K_p N$. Para ver qué papel juega $N$ conviene armar la ecuación característica con las dos partes del lazo, $1 + C(s)G(s) = 0$:

$$1 + \frac{K_p(1 + T_d s)}{1 + T_d s/N}\cdot\frac{K}{s(s+a)} = 0$$

Multiplicando por $s(s+a)(1 + T_d s/N)$ y agrupando por potencias de $s$ queda un polinomio de tercer grado,

$$\frac{T_d}{N}s^3 + \left(1 + \frac{a\,T_d}{N}\right)s^2 + (a + K_p K T_d)\,s + K_p K = 0$$

que es el mismo que se analiza por Routh en 5.3. Ahora entra el diseño, $T_d = 1/a$: como $a\,T_d = 1$ y $K_p K T_d = K_p K/a = K_v$, el polinomio se simplifica a

$$\frac{T_d}{N}s^3 + \left(1 + \frac{1}{N}\right)s^2 + (a + K_v)\,s + a\,K_v = 0$$

Se verifica que $s = -a$ es raíz (reemplazando, los términos se cancelan de a pares), así que factoriza como

$$(s + a)\left[\frac{T_d}{N}s^2 + s + K_v\right]$$

El primer factor es el polo que el cero cancela; lo que decide el desempeño es el corchete, un cuadrático con coeficientes $T_d/N$, $1$ y $K_v$. Sus raíces son reales solo si el discriminante no es negativo:

$$\Delta = 1^2 - 4\,\frac{T_d}{N}\,K_v \ge 0 \quad\Rightarrow\quad N \ge 4K_v T_d = 254$$

Con $N = 500$ el corchete, dividido por $T_d/N$, queda $s^2 + 3933\,s + 1{,}967\cdot10^{6}$, con dos raíces reales: $-588$ y $-3345$ (fig. 4). Ambas reales, así que sigue sin sobrepaso; el dominante ($-588$) da $t_s = 4/588 = 6{,}8\ \text{ms}$ y $t_r = 3{,}7\ \text{ms}$. Como la suma de las raíces vale $-N/T_d$, el polo del filtro está en $-3933\ \text{s}^{-1}$, unas 8 veces más lejos que $K_v$: por eso una raíz ($-588$) queda pegada al $-K_v = -500$ de diseño y la otra al polo del filtro. Un valor como $N = 10$ tampoco sirve acá: el polo del filtro quedaría en $-78{,}7\ \mathrm{s^{-1}}$, por debajo de $K_v$, y el mismo corchete queda $s^2 + 78{,}7\,s + 39350$, con polos complejos $-39 \pm j194$ y $\zeta \approx 0{,}2$, y reaparece el sobrepaso.

**Costo del filtro rápido:** la ganancia a alta frecuencia es Kp·N = 1,94·10⁶ V/m: **una cuenta del encoder (10 µm) mueve la acción de control 19 V**. Hay que filtrar la medición o derivar sobre una velocidad estimada; se retoma en las conclusiones.

![Fig. 4: Lugar de raíces del PD con cancelación del polo en −7,87.](../figuras/fig04_ldr_PD.png)

Notamos que son dos paneles del *mismo* diseño, con escalas muy distintas, y no debemos confundirlos. A la izquierda está el PD ideal sin filtro: el lazo se reduce a $K_v/s$ y el lugar es una recta real, con el único polo de lazo cerrado en $-K_v$ (cuadrado rojo). A la derecha está el PD real con filtro ($N = 500$), dibujado con una escala unas cuatro veces más ancha: los cuadrados rojos son los dos polos reales de lazo cerrado ($-588$ y $-3345$) y las ramas ya no escapan por el eje imaginario, porque el polo del filtro obliga a las raíces a quedarse sobre el eje real. La subsección siguiente ordena todos estos números en las funciones $L(s)$ y $T(s)$.

#### El lazo cerrado final

Juntando las piezas, el diseño completo sobre la planta nominal es la planta $G(s)$ con el PD filtrado $C(s)$:

$$G(s) = \frac{K}{s(s+a)} = \frac{1{,}015}{s\,(s + 7{,}87)}, \qquad C(s) = K_p\,\frac{1 + T_d s}{1 + T_d s/N} = 3876\,\frac{1 + 0{,}127\,s}{1 + 0{,}000254\,s}$$

El lazo abierto es $L(s) = C(s)G(s)$. Como $T_d = 1/a$, el cero del PD cancela el polo de la planta en $-7{,}87$ y, llevando el filtro a la forma $Na = N/T_d$, el lazo queda

$$L(s) = \frac{K_p K N}{s\,(s + N/T_d)} = \frac{K_v\,(N/T_d)}{s\,(s + N/T_d)} = \frac{1{,}967\cdot10^{6}}{s\,(s + 3933)}$$

y el lazo cerrado, con realimentación unitaria, es

$$T(s) = \frac{L(s)}{1 + L(s)} = \frac{1{,}967\cdot10^{6}}{s^2 + 3933\,s + 1{,}967\cdot10^{6}}$$

Sus polos son $-588$ y $-3345\ \mathrm{s^{-1}}$: el dominante ($-588$) fija $t_s \approx 6{,}8\ \text{ms}$ y $t_r \approx 3{,}7\ \text{ms}$, sin sobrepaso porque ambos son reales. Esta última es la forma entrada-salida (la que devuelve `minreal` en Octave): sin cancelar, el polinomio característico es el cúbico de arriba, $(s + 7{,}87)\left[\frac{T_d}{N}s^2 + s + K_v\right]$, y el polo en $-7{,}87$ cancelado no participa de la respuesta nominal, aunque sigue siendo un modo interno que reaparece cuando la saturación rompe la cancelación (ver 6.4).

### 5.3 Estabilidad del lazo cerrado (Routh-Hurwitz)

El lugar de raíces y `pole()` sirven, pero son herramientas de software: muestran el resultado, no lo demuestran. Por eso agregamos la verificación analítica con Routh-Hurwitz, aplicada al polinomio característico del lazo cerrado.

**Con el P solo** el característico es $s^2 + 7{,}87\,s + 1{,}015\,K_p = 0$. La tabla de Routh se reduce a pedir coeficientes positivos, es decir $K_p > 0$, y no aparece ninguna cota superior porque el coeficiente de $s$ no depende de la ganancia. Conclusión: **ninguna ganancia proporcional positiva desestabiliza el lazo**. El problema del P nunca fue la estabilidad, sino el desempeño (ts y error de rampa).

**Con el PD real** el característico pasa a ser de tercer orden. Partimos de $1 + C(s)G(s) = 0$, con realimentación unitaria:

$$1 + \frac{K_p(1 + T_d s)}{1 + T_d s/N}\cdot\frac{K}{s(s+a)} = 0$$

y multiplicando por $s(s+a)(1 + T_d s/N)$:

$$\frac{T_d}{N}s^3 + \left(1 + \frac{a\,T_d}{N}\right)s^2 + \left(a + K_p K T_d\right)s + K_p K = 0$$

Con los valores del diseño ($K_p = 3876\;\mathrm{V/m}$, $K = 1{,}015$, $a = 7{,}87\;\mathrm{s^{-1}}$, $T_d = 0{,}127\;\mathrm{s}$ y $N = 500$):

$$2{,}542\cdot10^{-4}\,s^3 + 1{,}002\,s^2 + 507{,}9\,s + 3933 = 0$$

| | Columna 1 | Columna 2 |
|---|---|---|
| $s^3$ | $2{,}542\cdot10^{-4}$ | $507{,}9$ |
| $s^2$ | $1{,}002$ | $3933$ |
| $s^1$ | $506{,}9$ | |
| $s^0$ | $3933$ | |

con $b_1 = \dfrac{1{,}002 \times 507{,}9 - 2{,}542\cdot10^{-4}\times 3933}{1{,}002} = 506{,}9$.

Los cuatro elementos de la primera columna son positivos: no hay cambios de signo, así que **no hay raíces en el semiplano derecho** y el lazo cerrado es estable.

**¿Y el filtro, no desestabiliza?** Con $T_d = 1/a$ la cancelación es exacta y $b_1$ queda con una forma muy simple. Si escribimos $K_v = K_p K/a = 500$, resulta:

$$b_1 = \frac{(1 + 1/N)(a + K_v) - K_v/N}{1 + 1/N} = \frac{a + K_v + a/N}{1 + 1/N}$$

Los tres términos del numerador son positivos para cualquier $N > 0$, así que Routh se cumple **para todo $N$**. O sea: la estabilidad no es lo que nos limita a la hora de elegir $N$; lo que nos limita es el desempeño (polos reales, $N \ge 254$) y el ruido (sección 5.2).

**Verificación con `pole()`.** Con $T_d = 1/a$ el polinomio factoriza exactamente:

$$D(s) = (s + a)\left[\frac{T_d}{N}s^2 + s + K_v\right] = (s + 7{,}87)\left(2{,}542\cdot10^{-4}\,s^2 + s + 500\right)$$

Las raíces son $s = -7{,}87$ y las del cuadrático $s^2 + 3933\,s + 1{,}967\cdot10^{6} = 0$, que dan $-587{,}9$ y $-3345{,}4$. `pole(feedback(L,1))` devuelve exactamente esos dos últimos valores porque `minreal` cancela el par polo-cero en $-7{,}87$: el polo que el PD cancela no desaparece del polinomio característico, pero deja de participar de la dinámica (salvo cuando algo rompe la cancelación, como la saturación, ver 6.4). La conclusión de Routh y la de `pole()` coinciden: los tres polos están en el semiplano izquierdo.

## 6. Simulación y verificación

### 6.1 Escalón en zona lineal (fig. 5)
Se verifica con un escalón de **10 µm**: el PD tiene una ganancia a alta frecuencia de 1,94·10⁶ V/m, así que solo es lineal (sin saturar ±24 V) hasta escalones de 12,4 µm. Un escalón de 1 mm pediría 1938 V y saturaría el driver (6.4), así que no sirve para verificar el diseño lineal. El escalón de 10 µm coincide con una cuenta del encoder; los desplazamientos grandes no se piden como escalón sino con el perfil trapezoidal (6.4), que es la referencia que usa la impresora.
| | Mp | ts (2 %) | tr | ¿Cumple? |
|---|---|---|---|---|
| Mejor P | 0 % | 1,48 s | 0,85 s | No (ts) |
| **PD** | **0 %** | **6,98 ms** | 3,84 ms | **Sí** |
| Especificación | ≤ 1 % | ≤ 10 ms | | |

Sobre el modelo completo (con $L_a$) el mismo PD da ts = 6,88 ms y Mp = 0 %, lo que valida despreciar $L_a$ (sección 3.3).

![Fig. 5: Respuesta al escalón: mejor P vs PD.](../figuras/fig05_escalon_P_vs_PD.png)

Arriba y abajo se grafican las *mismas* dos respuestas (azul: mejor P; roja: PD) al mismo escalón de 10 µm, solo que con dos escalas temporales distintas. En el panel de 30 ms la curva azul parece plana, pero no vale cero: es tan lenta que en esa ventana apenas se movió, y el círculo azul de abajo recién aparece a los 1,48 s. Las líneas punteadas horizontales son la banda del 2 % y los círculos marcan dónde cada respuesta entra en ella, es decir, el $t_s$. La vertical punteada de arriba es el límite de especificación, 10 ms: el círculo rojo del PD queda a la izquierda (6,98 ms) y el del P ni siquiera entra en ese panel.

### 6.2 Rampa de 200 mm/s (fig. 6)
En régimen: **P = 102 mm (no cumple)**, **PD = 0,40 mm (cumple)**, tal como predice v/Kv.

![Fig. 6: Error de seguimiento ante una rampa de 200 mm/s.](../figuras/fig06_rampa_error.png)

Notamos que los dos paneles **no comparten escala vertical**. Arriba, el error del mejor P se dibuja en «escala grande» porque estabiliza en 102 mm, unas 250 veces el error del PD; abajo, el error del PD se dibuja en «escala chica» para que se vea algo. Comparar la altura visual de las dos curvas engaña: en el panel de abajo la curva parece alcanzar casi el mismo tamaño que arriba, pero sus valores son 250 veces menores. En ambos paneles la línea punteada es el límite de especificación (0,5 mm) y podemos ver el valor en régimen, al final del transitorio: el P queda dos órdenes de magnitud por encima del límite y el PD, por debajo.

### 6.3 Acción de control (fig. 7)
- Rampa de 200 mm/s en régimen: Va = 1,55 V. Pero una rampa ideal (salto de velocidad de 0 a 200 mm/s) pide un pico inicial de **80 V** por el término derivativo (Kd·v) → satura.
- Escalón de 1 mm: el PD pide un pico de **1938 V** (= Kp·N·1 mm) → satura. Sin saturar solo se pueden pedir escalones de hasta 12 µm. Es el punto débil de cancelar un polo lento con un PD de filtro rápido.

![Fig. 7: Acción de control del PD en rampa y ante escalón.](../figuras/fig07_accion_control.png)

Arriba está la tensión que pide el PD (modelo lineal, sin saturación) ante el escalón chico de 10 µm usado en §6.1: el pico llega a unos 19 V, justo por debajo de las líneas punteadas de ±24 V del driver. Abajo está la misma señal ante la rampa de 200 mm/s: el pico inicial es el aporte derivativo ($K_d \cdot v$) y el valor constante al que baja después es la tensión necesaria para mantener la velocidad. En los dos paneles, todo lo que supera la línea punteada de 24 V es tensión que el driver real no puede entregar, y por eso esas respuestas tienen que reevaluarse con saturación (§6.4).

### 6.4 Simulación con no linealidades
- **Escalón de 10 mm con saturación ±24 V (fig. 8):** la tensión queda saturada solo 1 a 2 ms, sin sobrepaso, pero la saturación rompe la cancelación polo-cero y queda excitado el modo lento de la planta (−7,87 s⁻¹, τ = 127 ms): **ts ≈ 0,50 s**. Con el motor real manda la saturación, no el controlador, y los escalones grandes no son utilizables. Mitigación: referencia con perfil trapezoidal

![Fig. 8: Escalón con saturación del driver a ±24 V.](../figuras/fig08_escalon_saturacion.png)

Arriba, la posición ante un escalón de 10 mm: la curva negra punteada es el PD *lineal* (el mismo de la figura 5, sin saturación) y en esta escala de 800 ms prácticamente desaparece, porque para cuando termina el eje el PD lineal ya llegó hace rato; la roja es el PD con el driver saturado y la azul, el mejor P también saturado. Abajo se ve por qué: la tensión pedida queda pegada a los rieles de ±24 V durante el primer tramo. La lección de la figura es la cola lenta de la curva roja una vez que la tensión sale de saturación: ahí el modo cancelado en $-7{,}87$ sigue presente y el $t_s$ se estira a unos 0,50 s, aunque el primer tramo fue rapidísimo.

- **Movimiento real de 20 mm con perfil trapezoidal (200 mm/s, 10 m/s²):**
  - *Sin fricción seca (solo saturación):* el PD ni satura (Va máx 11,3 V), el error máximo es **0,40 mm (cumple)** y el error final queda en cero.
  - *Con saturación y fricción seca (Fc ≈ 2 N en la cama + 0,24 N equivalentes del motor):* Va máx 13,4 V (no satura), pero el error máximo sube a **0,70 mm (no cumple 0,5 mm)** y la cama se detiene con un **error final de 343 µm**. La cota teórica del error final por fricción seca es (r·Fc + TF)·Ra/(Kt·Kp) = 552 µm, porque este motor es mucho más "blando": su rigidez de posición es Kp·Kt/(Ra·r) ≈ 4,1·10³ N/m.
  - *Con el mejor P:* la cama ni arranca, porque 15 V/m × 20 mm = 0,3 V no alcanza a vencer la fricción (≈ 2,1 V).

![Fig. 9: Perfil trapezoidal de 20 mm con saturación y fricción seca.](../figuras/fig09_trapezoidal.png)

La referencia trapezoidal en sí no está dibujada: arriba se grafica el error $e = r - x$, abajo la tensión de control. En el panel de arriba, la azul es el error con el mejor P (ni siquiera arranca, porque su tensión no vence la fricción seca), la roja es el PD con fricción seca y la verde punteada es el mismo PD *sin* fricción seca, solo con saturación. La distancia entre la verde y la roja es, aislado, el costo de la fricción de Coulomb: con ella el error máximo sube de 0,40 a 0,70 mm (línea punteada: límite de 0,5 mm) y al final del movimiento queda un error estático de 343 µm, porque sin integrador el PD no tiene fuerza para vencerla del todo. Abajo se confirma que en ningún momento se satura: el problema acá no es el driver, es la fricción.

## 7. Robustez ante cambio de masa y perturbaciones

### 7.1 Cambio de masa (PD fijo, diseñado para 1,0 kg) (figs. 10–12)
¿Qué pasa si cambia la masa? Cambia el polo de la planta, y la cancelación que habíamos hecho a medida deja de ser exacta:

| m [kg] | Polo planta | Kv | Polos LC | Mp | ts | Error rampa | Cumple |
|---|---|---|---|---|---|---|---|
| 0,5 | −15,3 | 500 | −2166, −1775, −7,8 | 0 % | 3,3 ms | 0,40 mm | Sí |
| 0,8 | −9,76 | 500 | −3161, −774, −7,8 | 0 % | 5,6 ms | 0,40 mm | Sí |
| 1,0 | −7,87 | 500 | −3345, −588, −7,87* | 0 % | 7,0 ms | 0,40 mm | Sí |
| 1,3 | −6,09 | 500 | −3498, −434, −7,9 | 0,4 % | 8,9 ms | 0,40 mm | Sí |
| 2,0 | −4,00 | 500 | −3661, −269, −8,0 | 1,3 % | 12,8 ms | 0,40 mm | No |

\* cancelado por el cero.

- **Kv no depende de la masa** (Kv = Kp·r·Kt / (Ra·B + Kt·Ke))(la masa no aparece en esa expresión): el error de seguimiento en régimen es el mismo con cualquier carga que le pongamos.
- En el transitorio sí se nota el dipolo (fig. 11): con 1,3 kg el error de rampa llega a 0,507 mm a los 13 ms y recién baja de 0,5 mm a los 24 ms; después sigue bajando despacio (τ = 127 ms) hasta 0,40 mm. Con 0,8 kg pasa al revés: el error arranca más chico y sube de a poco hasta 0,40 mm. Por encima de ≈ 1,28 kg ese pico ya supera los 0,5 mm. No cambia la verificación, porque la especificación es sobre el error en régimen y, además, la referencia real no es una rampa que arranca de golpe sino el trapezoidal, que acelera de a poco.
- Más liviana: el polo de la planta se aleja del cero, el modo lento casi no se excita y la respuesta sale más rápida, sin sobrepaso.
- Más pesada: el polo dominante de lazo cerrado se vuelve más lento (−434 con 1,3 kg, −269 con 2 kg) y empieza a aparecer algo de sobrepaso.
- Barrido de 0,5 a 3 kg: **cumple todas las especificaciones entre 0,5 y ≈ 1,48 kg**. Por encima de ≈ 1,48 kg el ts supera los 10 ms y por encima de ≈ 1,78 kg el sobrepaso supera el 1 %. El límite de masa lo pone el ts y no el sobrepaso.

![Fig. 10: Respuesta al escalón con el PD fijo para 1,0 kg y distintas masas.](../figuras/fig10_robustez_escalon.png)

Es la respuesta al mismo escalón de 1 mm en una ventana de 20 ms, con el *mismo* controlador PD diseñado para 1,0 kg (curva negra, la nominal) y dos masas extremas: 0,8 kg en azul y 1,3 kg en rojo. La línea punteada es el 98 % del escalón, para leer el $t_s$ de cada curva. No están graficadas las cinco masas de la tabla de §7.1, solo estas tres. Notamos que es el modelo lineal, sin saturación, y por eso un escalón de 1 mm acá «funciona» aunque en §6.4 vimos que con el driver real saturaría; lo que se está probando en esta figura es solo el efecto de la masa sobre los polos, no el comportamiento completo.

![Fig. 11: Error de seguimiento en rampa para distintas masas.](../figuras/fig11_robustez_rampa.png)

Mismos colores que la figura 10, ahora para el error ante la rampa: la línea punteada es el límite de 0,5 mm y todas las curvas terminan en el mismo valor, 0,40 mm, porque $K_v$ no depende de la masa. El fenómeno interesante está al principio y la escala de 1000 ms lo esconde: podemos verlo en los primeros 25 ms, no en la cola larga. Con 1,3 kg (roja) el error arranca con un pico por encima de 0,5 mm (es el dipolo polo-cero que deja la cancelación imperfecta) y después baja despacio, con $\tau = 127\ \text{ms}$, hasta el mismo 0,40 mm. Con 0,8 kg pasa al revés: arranca chico y sube de a poco. La cola larga y suave que domina la figura es solo ese modo lento decayendo; el dato que importa para la especificación es el pico inicial, casi invisible a esta escala.

![Fig. 12: Barrido de masa de 0,5 a 3 kg: verificación de especificaciones.](../figuras/fig12_barrido_masa.png)

Los dos paneles comparten el eje de masa, de 0,5 a 3 kg, y la variable cambia de color solo para distinguirlos entre sí (roja: sobrepaso; azul: $t_s$), no dos escenarios distintos. Arriba, el sobrepaso en % contra su límite del 1 %; abajo, el $t_s$ (2 %) en ms contra su límite de 10 ms. Cada intersección de una curva con su línea punteada es una «masa máxima admisible» para esa especificación: donde la curva cruza hacia arriba, esa condición deja de cumplirse. Como la curva de $t_s$ cruza primero (a $\approx$ 1,48 kg) y la de sobrepaso recién a $\approx$ 1,78 kg, el límite de masa del diseño lo impone el tiempo de establecimiento y no el sobrepaso.

### 7.2 Perturbación brusca (fig. 13)
Golpe de 5 N durante 20 ms con la cama quieta: desplazamiento máximo **175 µm con PD** (9,1 mm con el mejor P), y vuelve a 0 al cesar; la tensión pedida llega a 4,8 V. Si la fuerza durara indefinidamente el error constante sería F·r·Ra/(Kt·Kp) = 1,23 mm, porque el controlador no tiene integrador y el integrador de la planta está después del punto donde entra la perturbación. 175 µm son unas 17 cuentas del encoder (10 µm) y 14 micropasos de la máquina original: **ya no es despreciable**, y junto con el error por fricción seca (sección 6.4) indica que con este motor una acción integral (PID) o una ganancia mayor mejoraría el posicionamiento final. Se mantiene el PD, que cumple las tres especificaciones del modelo lineal, y la fricción seca y las perturbaciones sostenidas quedan como **limitación**; agregar la acción integral queda como trabajo futuro (sección 8).

![Fig. 13: Respuesta ante una perturbación de 5 N durante 20 ms.](../figuras/fig13_perturbacion.png)

El pulso de fuerza (5 N entre 5 y 25 ms) no está dibujado: arriba se ve el desplazamiento que produce, en azul con el mejor P y en rojo con el PD, y abajo la tensión de control que cada uno aplica para volver. La ventana temporal es de 600 ms, así que el pulso aparece como el primer pico a la izquierda; el desplazamiento máximo del PD, 175 µm, se lee ahí. La escala está dominada por el P (9,1 mm), por eso la curva roja del PD parece pegada al eje, pero no es cero: es unas 50 veces menor. Después de que cesa el pulso, ambas curvas vuelven a cero con la cola lenta del modo de 127 ms, y en el panel de abajo la tensión del PD llega a unos 4,8 V, muy lejos de saturar: el problema de esta figura no es el driver sino cuántas cuentas del encoder (10 µm) representan esos 175 µm.

## 8. Conclusiones

En este trabajo modelamos el eje Y de una impresora 3D de cama móvil, tomando como referencia la Bambu Lab A1, y diseñamos un controlador para la posición de la cama que cumple con las especificaciones planteadas a partir de la calidad de impresión.

Partimos del modelado de cada parte del sistema (motor de CC, polea, correa y cama) usando los parámetros de la hoja de datos del motor Portescap 25GST2R82-216P.1, y obtuvimos la función de transferencia de la planta. Verificamos que podíamos despreciar la inductancia del motor, ya que su polo queda muy lejos del polo mecánico y la diferencia en el tiempo de establecimiento es menor al 2 %. Del análisis a lazo abierto vimos que la planta es de tipo uno, con un polo en el origen y otro en s = −7,87, por lo que ante un escalón de tensión la posición crece sin límite y es necesario cerrar el lazo con un controlador.

Con el lugar de raíces del controlador proporcional comprobamos que ninguna ganancia cumple las tres especificaciones al mismo tiempo: si buscamos que no haya sobrepaso, el tiempo de establecimiento es de 1,48 s y el error ante la rampa de 102 mm, y si subimos la ganancia para bajar el error, el sobrepaso llega al 80 %. Por eso elegimos un controlador PD, ubicando el cero sobre el polo en −7,87 para cancelarlo. De esta forma el sistema a lazo cerrado se comporta como uno de primer orden, lo que asegura un sobrepaso nulo. Con Kv = 500 s⁻¹ obtuvimos un tiempo de establecimiento de 6,98 ms, menor a los 10 ms pedidos, y un error de seguimiento de 0,40 mm ante una rampa de 200 mm/s, menor a los 0,5 mm de la especificación.

Las simulaciones con no linealidades mostraron las limitaciones del diseño. Como el polo que se cancela es lento, el PD necesita mucha ganancia en la parte derivativa y ante escalones grandes satura el driver de 24 V; en ese caso la cancelación deja de valer y el tiempo de establecimiento sube a 0,5 s. Esto no afecta el uso normal, porque la impresora no pide escalones sino movimientos con perfil trapezoidal, y ahí el controlador trabaja con 11 a 13 V sin saturar. También vimos que la fricción seca deja un error final de unos 0,34 mm y que una perturbación de 5 N durante 20 ms desplaza la cama 175 µm, aunque después vuelve a la posición pedida.

Frente al cambio de masa de la cama, el controlador diseñado para 1 kg sigue cumpliendo las especificaciones entre 0,5 y 1,48 kg aproximadamente, y el error de seguimiento en régimen no depende de la masa.

Como limitaciones, señalamos que la fricción viscosa de la cama ($b_c$) es una estimación sin validar y condiciona $K_v$; que el uso continuo a 10 m/s² supera la corriente continua del motor (1,93 A eficaces contra 1,45 A); y que el modelo supone driver de tensión sin lazo de corriente, correa rígida, sensor supuesto y controlador continuo, cuando la implementación real sería digital y la A1 real usa un paso a paso en lazo abierto, no este servo.

De esta manera aplicamos los temas vistos en la materia: el modelado de un sistema físico, su análisis a lazo abierto, el diseño de un compensador con el lugar de raíces y la verificación por simulación en Octave. Como trabajo futuro nos quedaría agregar una acción integral (PID) para eliminar el error que dejan la fricción seca y las perturbaciones sostenidas, y medir la fricción de la cama, que en este trabajo estimamos nosotros.

## 9. Bibliografía

1. Bambu Lab. *Layer Shift: Causes and Solutions* (wiki de soporte). Disponible en: <https://wiki.bambulab.com/en/knowledge-sharing/layer-shifts>
2. Omron. *E6B2-C Rotary Encoder Datasheet* (encoder incremental, 1000 P/R, salida NPN a colector abierto, 100 kHz). Disponible en: <https://www.ia.omron.com/data_pdf/cat/e6b2-c_ds_e_6_3_csm491.pdf>
3. Infineon (ams). *AS5311 High-Resolution Magnetic Linear Encoder Datasheet* (resolución 0,488 µm). Disponible en: <https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5311-datasheet-en.pdf>
4. Analog Devices. *Mastering Precision: Understanding Microstepping in Motion Control*. Disponible en: <https://www.analog.com/en/resources/analog-dialogue/articles/mastering-precision-understanding-microstepping.html>
5. Ogata, K. *Ingeniería de Control Moderna*, 5.ª ed., Pearson.
6. Apuntes y presentaciones de la cátedra Sistemas de Control I (Ing. Pedroni).
7. Bambu Lab A1 – especificaciones técnicas. Disponible en: <https://bambulab.com/en/a1/tech-specs>
8. Portescap. *25GST2R82 Brush DC Coreless Motor – Specifications* (hoja de datos V012024, 2024; columna 216P: 24 V, Ra = 3,3 Ω, kM = 22 mN·m/A, kE = 2,30 mV/rpm, L = 0,10 mH, J = 10 g·cm², τm = 6,8 ms, fricción 1,54 mN·m, Ie máx = 1,45 A, par continuo 30 mN·m, par de bloqueo 160 mN·m). Disponible en: <https://www.portescap.com/en/products/brush-dc-motors/25gst2r82-brush-dc-coreless-motor>
9. Gates Corporation. *PowerGrip GT2 Belt Drive System* (correa y polea dentada GT2, paso 2 mm). Disponible en: <https://www.gates.com/us/en/power-transmission/synchronous-belts/rubber-synchronous-belts.p.9231-000000-000000.html>
10. Portescap. *MR2 Magneto-Resistive Encoder* (compatible con la serie 25GST, hasta 512 líneas por vuelta). Disponible en: <https://datasheets.globalspec.com/ds/danaher/mr2/a00b93ee-46ba-4f9b-b914-5a1cc2a8e019>

## Anexo A – Código Octave
Para el PDF dejamos un script único, `octave/tfi_eje_y.m`, que junta todo (planta, LdR del P y del PD, escalón de 10 µm, rampa, acción de control, saturación, masa y perturbación) y da los mismos números que correr la carpeta `octave/` con `run_all.m`. El bloque de parámetros de esta versión es este:

```matlab
Ra = 3.3; La = 0.10e-3; Kt = 0.022; Ke = Kt;      % Portescap 25GST2R82-216P.1 [8]
Jm = 1.0e-6; Jp = 0.3e-6; m = 1.0; r = 0.04/(2*pi);
TF = 1.54e-3; bc = 4.5; B = bc*r^2;                % TF de la hoja [8]; bc estimado
Jeq = Jm + Jp + m*r^2;
K = r*Kt/(Ra*Jeq);                                 % 1.015
a = (Ra*B + Kt*Ke)/(Ra*Jeq);                       % 7.87
Kv = 500; Td = 1/a; Kp = Kv*a/K; N = 500;          % Kp = 3876 V/m
```
