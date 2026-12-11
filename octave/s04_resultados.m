%% s04_resultados.m  -  Verificacion de especificaciones (modelo lineal): mejor P vs PD
close all; pkg load control;
P = parametros(); E = especificaciones(); D = disenio();
G = P.G;
T_P  = feedback(D.C_P*G, 1);   T_PD  = feedback(D.C_PD*G, 1);
U_P  = feedback(D.C_P, G);     U_PD  = feedback(D.C_PD, G);    % R -> u (accion de control)

% ---------- Escalon chico de 10 um (zona lineal, limite 12,4 um) ----------
A = 10e-6; t = linspace(0, 30e-3, 6001)';
yP = A*step(T_P, t); yPD = A*step(T_PD, t);
tP = linspace(0, 2, 4001)';                    % el mejor P tarda ~1,5 s: ventana propia
mP = metricas(tP, A*step(T_P, tP), A); mPD = metricas(t, yPD, A);
printf('\n=== 8.1 Escalon de %.0f um (lineal) ===\n', A*1e6);
printf('              Mp [%%]   ts(2%%) [ms]   tr [ms]\n');
printf('Mejor P     %7.2f   %9.2f    %7.2f\n', mP.Mp, mP.ts*1e3, mP.tr*1e3);
printf('PD          %7.2f   %9.2f    %7.2f\n', mPD.Mp, mPD.ts*1e3, mPD.tr*1e3);
printf('Espec.        %5.0f   <= %6.0f\n', E.Mp_max, E.ts_max*1e3);

yP2 = A*step(T_P, tP); yPD2 = A*step(T_PD, tP);
f = figure('visible','off');
subplot(2,1,1);                                % primeros 30 ms: se ve el PD
plot(t*1e3, yP*1e6, 'b', t*1e3, yPD*1e6, 'r', 'linewidth', 1.5); grid on; hold on;
plot([0 30], A*1e6*[0.98 0.98], 'k:', [0 30], A*1e6*[1.02 1.02], 'k:');
plot(mPD.ts*1e3, A*1e6*0.98, 'ro', 'markersize', 8, 'linewidth', 1.5);
plot([10 10], [0 1.2*A*1e6], 'k--');
axis([0 30 0 1.2*A*1e6]); ylabel('x [um]');
title(sprintf('Escalon de %.0f um: primeros 30 ms', A*1e6));
legend('Mejor P', sprintf('PD (ts = %.1f ms)', mPD.ts*1e3), 'banda 2 %', 'location', 'east');
subplot(2,1,2);                                % 2 s: se ve el mejor P
plot(tP*1e3, yP2*1e6, 'b', tP*1e3, yPD2*1e6, 'r', 'linewidth', 1.5); grid on; hold on;
plot([0 2000], A*1e6*[0.98 0.98], 'k:', [0 2000], A*1e6*[1.02 1.02], 'k:');
plot(mP.ts*1e3, A*1e6*0.98, 'bo', 'markersize', 8, 'linewidth', 1.5);
axis([0 2000 0 1.2*A*1e6]); xlabel('t [ms]'); ylabel('x [um]');
title('Escalon de 10 um: escala larga (2 s)');
legend(sprintf('Mejor P (ts = %.0f ms)', mP.ts*1e3), 'PD', 'location', 'southeast');
guardar_fig(f, 'fig05_escalon_P_vs_PD');

% ---------- Rampa a 200 mm/s (velocidad de impresion) ----------
t = linspace(0, 2, 8001)'; r = E.v_imp*t;      % 2 s: el mejor P tarda ~1,5 s en acercarse a v/Kv
yP = lsim(T_P, r, t); yPD = lsim(T_PD, r, t);
eP = r - yP; ePD = r - yPD;
printf('\n=== 8.2 Rampa de %.0f mm/s ===\n', E.v_imp*1e3);
printf('Error de seguimiento en regimen: P = %.3f mm | PD = %.3f mm | espec. <= %.1f mm\n', ...
       eP(end)*1e3, ePD(end)*1e3, E.ess_rampa_max*1e3);
printf('Teorico v/Kv: P = %.3f mm | PD = %.3f mm\n', E.v_imp/(D.Kp_P*P.b0/P.a1)*1e3, E.v_imp/D.Kv*1e3);
f = figure('visible','off');
subplot(2,1,1); plot(t*1e3, eP*1e3, 'b', 'linewidth', 1.5); grid on; hold on;
plot([0 2000], E.ess_rampa_max*1e3*[1 1], 'k--');
ylabel('e_P [mm]'); title('Rampa de 200 mm/s: error del mejor P (escala grande)');
legend('Mejor P', 'limite especificado', 'location', 'northwest');
subplot(2,1,2); plot(t*1e3, ePD*1e3, 'r', 'linewidth', 1.5); grid on; hold on;
plot([0 2000], E.ess_rampa_max*1e3*[1 1], 'k--');
xlabel('t [ms]'); ylabel('e_{PD} [mm]'); title('Rampa de 200 mm/s: error del PD (escala chica)');
legend('PD', 'limite especificado', 'location', 'southeast');
guardar_fig(f, 'fig06_rampa_error');

% ---------- Accion de control (lineal, sin saturar) ----------
t = linspace(0, 10e-3, 20001)';
uS = A*step(U_PD, t);  uR = lsim(U_PD, E.v_imp*t, t);
printf('\n=== 8.3 Accion de control del PD (modelo lineal) ===\n');
printf('Escalon %.0f um : u pico = %.1f V (teorico Kp*N*A = %.1f V), driver +-%d V\n', A*1e6, max(abs(uS)), D.Kp*D.N*A, P.Vmax);
printf('Rampa 200mm/s: u pico = %.1f V, u regimen = %.1f V (el pico supera los +-%d V del driver)\n', max(abs(uR)), uR(end), P.Vmax);
printf('Escalon maximo sin saturar: %.3f mm\n', P.Vmax/(D.Kp*D.N)*1e3);
f = figure('visible','off');
subplot(2,1,1); plot(t*1e3, uS, 'r', 'linewidth', 1.5); grid on; hold on; plot([0 10], P.Vmax*[1 1], 'k--', [0 10], -P.Vmax*[1 1], 'k--');
ylabel('u [V]'); title(sprintf('Accion de control del PD: escalon de %.0f um (lineal)', A*1e6));
subplot(2,1,2); plot(t*1e3, uR, 'r', 'linewidth', 1.5); grid on; hold on; plot([0 10], P.Vmax*[1 1], 'k--');
xlabel('t [ms]'); ylabel('u [V]'); title('Accion de control del PD: rampa de 200 mm/s');
guardar_fig(f, 'fig07_accion_control');
