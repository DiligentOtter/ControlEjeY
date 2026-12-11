# TFI Sistemas de Control I – Control de posición del eje Y (Bambu Lab A1)

Control de posición de la cama (eje Y) de una impresora 3D Bambu Lab A1:
servomotor de CC Portescap 25GST2R82-216P.1 + polea GT2 + correa + cama. Planta G(s) = 1,015 / [s (s + 7,87)] [m/V],
controlador PD por cancelación de polos, comparación contra el mejor P, saturación del driver,
fricción seca, robustez ante cambio de masa y perturbación.

## Estructura
```
octave/      scripts de Octave (correr run_all.m)
figuras/     figuras generadas por los scripts (PNG)
informe/     informe (informe_TFI_Portescap_25GST.md) y armar_pdf.py para generar el PDF de entrega
```

## Cómo correrlo
1. Octave >= 6 con el paquete `control`: `pkg install -forge control`
2. En Octave: `cd octave` y `run_all`
3. Las figuras se regeneran en `figuras/` y los números salen por consola
   (copia en `octave/salida_run_all.txt`).

| Script | Qué hace | Sección del informe |
|---|---|---|
| `parametros.m` | Supuestos físicos y G(s) (acepta otra masa) | 3.1–3.3 |
| `especificaciones.m` | Mp, ts y error de rampa | 4 |
| `disenio.m` | Mejor P y PD con filtro | 5 |
| `s01_planta.m` | Polos, tipo, respuesta a lazo abierto, verificación | 3.5–3.7 |
| `s02_diseno_P.m` | LdR del P: por qué no alcanza | 5.1 |
| `s03_diseno_PD.m` | PD por cancelación, LdR | 5.2 |
| `s04_resultados.m` | Escalón, rampa, acción de control (P vs PD) | 6.1–6.3 |
| `s05_no_linealidades.m` | Saturación ±24 V, fricción seca, perfil trapezoidal | 6.4 |
| `s06_robustez_masa.m` | Masas 0,8 / 1,0 / 1,3 kg y barrido | 7.1 |
| `s07_perturbacion.m` | Golpe de 5 N sobre la cama | 7.2 |
| `tfi_eje_y.m` | Script único para el anexo (mismos números que `run_all.m`) | Anexo A |

## PDF de entrega
Desde la raíz: `python3 informe/armar_pdf.py --anio <año>` (necesita pandoc y Chrome/Chromium).
Genera `SanchezOliveto-Rojas.TFI.SCI<año>.pdf` con el informe, el código de `tfi_eje_y.m` y su salida.
Si quedan marcas pendientes ([COMPLETAR], [verificar ...]) avisa y no genera; `--borrador` genera igual para revisar.

## Criterios de la cátedra que respetamos
- El análisis "sin controlador" es solo a lazo abierto (nada de lazo cerrado antes de diseñar).
- Estabilidad con `pole()`, no Routh (no hay parámetro variable). El LdR se usa para diseñar.
- Diagrama de bloques con el controlador incluido.
- Se compara el mejor P contra el PD, no "sin control" contra PD.
