%% s03_diseno_PD.m  -  PD por cancelacion del polo de la planta
close all; pkg load control;
P = parametros(); E = especificaciones(); D = disenio();
G = P.G;

printf('\n=== 7.2 PD por cancelacion de polos ===\n');
printf('C(s) = Kp (1 + Td s) / (1 + Td s / N)\n');
printf('Td = 1/%.2f = %.3f ms -> cero en s = -%.2f (cancela el polo de la planta)\n', P.a1, D.Td*1e3, P.a1);
printf('Con la cancelacion (PD ideal): L(s) = Kp*b0/a1 / s = Kv / s\n');
printf('  Lazo cerrado de 1er orden: polo en s = -Kv -> Mp = 0 %% por construccion\n');
printf('  ts(2%%) = 4/Kv ; error de rampa = v/Kv\n');
Kv_ts = 4/E.ts_max;
printf('Condiciones: Kv >= %.0f (por ts) y Kv >= %.0f (por error de rampa)\n', Kv_ts, E.Kv_min);
printf('Se elige Kv = %.0f 1/s (25 %% de margen) -> Kp = Kv*a1/b0 = %.0f V/m = %.1f V/mm\n', D.Kv, D.Kp, D.Kp/1e3);
printf('Kd = Kp*Td = %.1f V s/m\n', D.Kp*D.Td);
printf('Filtro derivativo: N = %d -> polo en s = -%.0f (%.1f veces Kv)\n', D.N, D.N*P.a1, D.N*P.a1/D.Kv);

L = minreal(D.C_PD*G);
printf('\nL(s) con el PD real (cancelacion hecha):\n'); L
printf('Polos de lazo cerrado con el PD real (pole de feedback):\n');
pc = pole(feedback(L,1)); disp(pc.');
printf('Ambos reales -> sin sobrepaso. El polo dominante (%.0f) queda cerca de -Kv = -%.0f;\n', max(real(pc)), D.Kv);
printf('el otro (%.0f) lo introduce el filtro y es ~%.0f veces mas rapido.\n', min(real(pc)), min(real(pc))/max(real(pc)));

f = figure('visible','off');
subplot(1,2,1); rlocus(minreal(D.C_PDideal*G/D.Kp)); grid on; hold on;
hm = plot(-D.Kv, 0, 'rs', 'markersize', 10, 'linewidth', 2);
axis([-1000 100 -600 600]); title('LdR con PD ideal (cancelado): 1/s');
leyenda_ldr(hm, 'polo de lazo cerrado');
subplot(1,2,2); rlocus(minreal(D.C_PD*G/D.Kp)); grid on; hold on;
hm = plot(real(pc), imag(pc), 'rs', 'markersize', 10, 'linewidth', 2);
axis([-4000 150 -2500 2500]); title(sprintf('LdR con PD + filtro (N = %d)', D.N));
leyenda_ldr(hm, 'polos de lazo cerrado');
guardar_fig(f, 'fig04_ldr_PD');
