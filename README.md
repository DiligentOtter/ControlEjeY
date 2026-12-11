# TFI Sistemas de Control I – Control de posición del eje Y (Bambu Lab A1)

Código Octave del Trabajo Final Integrador. Control de posición de la cama (eje Y) de una impresora 3D Bambu Lab A1 con un servomotor de CC Portescap 25GST2R82-216P.1, polea GT2, correa y cama. Planta G(s) = 1,015 / [s (s + 7,87)] [m/V] y controlador PD por cancelación de polos.

## Estructura
```
octave/      scripts de Octave
figuras/     figuras generadas por los scripts
```

## Cómo correrlo
1. Octave con el paquete `control` (`pkg install -forge control`).
2. En Octave: `cd octave` y `run_all`.
3. Las figuras se guardan en `figuras/` y los resultados salen por consola (copia en `octave/salida_run_all.txt`).

`tfi_eje_y.m` es un script único con el mismo cálculo (salida en `octave/salida_tfi_eje_y.txt`).

| Script | Qué hace |
|---|---|
| `parametros.m` | Parámetros del motor y de la carga, y G(s) |
| `especificaciones.m` | Mp, ts y error de rampa |
| `disenio.m` | Mejor P y PD con filtro |
| `s01_planta.m` | Polos, tipo y respuesta a lazo abierto |
| `s02_diseno_P.m` | Lugar de raíces del P |
| `s03_diseno_PD.m` | PD por cancelación y lugar de raíces |
| `s04_resultados.m` | Escalón, rampa y acción de control (P vs PD) |
| `s05_no_linealidades.m` | Saturación ±24 V, fricción seca y perfil trapezoidal |
| `s06_robustez_masa.m` | Cambio de masa de la cama y barrido |
| `s07_perturbacion.m` | Perturbación de 5 N sobre la cama |
