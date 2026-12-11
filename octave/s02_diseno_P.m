%% s02_diseno_P.m  -  ¿Alcanza con un controlador proporcional? (LdR de Kp*G)
close all; pkg load control;
P = parametros(); E = especificaciones(); D = disenio();
G = P.G;

printf('\n=== 7.1 Controlador P: lugar de raices de Kp*G(s) ===\n');
% Punto de ruptura: d/ds[s(s+a1)] = 0 -> s = -a1/2
sb = -P.a1/2;
printf('Punto de ruptura sobre el eje real: s = %.1f\n', sb);
printf('Ganancia en el punto de ruptura (condicion de modulo): Kp = |s(s+a1)|/b0 = %.1f V/m\n', D.Kp_P);
printf('Para Kp mayor los polos se vuelven complejos -> aparece sobrepaso.\n');
printf('=> Mejor P sin sobrepaso: Kp = %.0f V/m (%.3f V/mm)\n', D.Kp_P, D.Kp_P/1e3);

Kv_P = D.Kp_P*P.b0/P.a1;
ts_P = 5.83/abs(sb);                 % polo doble: ts(2%) = 5,83/sigma
printf('  Kv = %.2f 1/s  -> error a %.0f mm/s = %.2f mm (espec. <= %.1f mm)\n', ...
       Kv_P, E.v_imp*1e3, E.v_imp/Kv_P*1e3, E.ess_rampa_max*1e3);
printf('  ts(2%%) = %.1f ms (espec. <= %.0f ms)\n', ts_P*1e3, E.ts_max*1e3);

% Si se sube Kp hasta cumplir el error de rampa, aparece sobrepaso:
Kp_v = E.Kv_min*P.a1/P.b0;
wn = sqrt(Kp_v*P.b0); z = P.a1/(2*wn); Mp = 100*exp(-pi*z/sqrt(1-z^2));
printf('  Con Kp = %.0f V/m (Kv = 400): zeta = %.2f, Mp = %.1f %% (espec. <= %.0f %%)\n', Kp_v, z, Mp, E.Mp_max);
printf('=> Ningun valor de Kp cumple a la vez Mp <= 1 %%, ts <= 10 ms y Kv >= 400. Hace falta un PD.\n');

f = figure('visible','off'); rlocus(G); hold on; grid on;
hm = plot(sb, 0, 'rs', 'markersize', 10, 'linewidth', 2);
r_v = roots([1 P.a1 Kp_v*P.b0]); plot(real(r_v), imag(r_v), 'm*', 'markersize', 12, 'linewidth', 2);
axis([-30 5 -25 25]); leyenda_ldr(hm, 'mejor P (polo doble)');
title('LdR con controlador P: Kp*G(s)');
text(sb+1, 2, sprintf('mejor P (Kp = %.0f)', D.Kp_P), 'color', 'r');
text(real(r_v(1))+1, abs(imag(r_v(1)))+1, sprintf('Kv = 400: Mp = %.1f%%', Mp), 'color', 'm');
guardar_fig(f, 'fig03_ldr_P');
