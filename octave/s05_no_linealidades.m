%% s05_no_linealidades.m  -  Saturacion del driver (+-24 V) y friccion seca
close all; pkg load control;
P = parametros(); E = especificaciones(); D = disenio();

% ---------- (a) Escalon de 10 mm: lineal vs con saturacion ----------
A = 10e-3; T = 0.8; ref = @(t) A*(t >= 0);   % 0,8 s: la saturacion excita el modo de 127 ms
[t, xL, uL] = sim_nl(P, D.C_PD, ref, T, struct('sat', false));
[~, xS, uS] = sim_nl(P, D.C_PD, ref, T, struct('sat', true));
[~, xSP, uSP] = sim_nl(P, D.C_P, ref, T, struct('sat', true));
mL = metricas(t, xL, A); mS = metricas(t, xS, A); mSP = metricas(t, xSP, A);
printf('\n=== 8.4 Escalon de 10 mm con saturacion del driver ===\n');
printf('                     Mp [%%]  ts [ms]  |u| max [V]\n');
printf('PD lineal (ideal)   %6.2f  %7.2f  %10.1f\n', mL.Mp, mL.ts*1e3, max(abs(uL)));
printf('PD saturado         %6.2f  %7.2f  %10.2f\n', mS.Mp, mS.ts*1e3, max(abs(uS)));
printf('Mejor P saturado    %6.2f  %7.2f  %10.2f\n', mSP.Mp, mSP.ts*1e3, max(abs(uSP)));
printf('Limite fisico: a 24 V la cama no supera %.0f mm/s -> 10 mm llevan al menos %.0f ms\n', ...
       P.Vmax*P.b0/P.a1*1e3, A/(P.Vmax*P.b0/P.a1)*1e3);

f = figure('visible','off');
subplot(2,1,1); plot(t*1e3, xL*1e3, 'k--', t*1e3, xS*1e3, 'r', t*1e3, xSP*1e3, 'b', 'linewidth', 1.5); grid on;
ylabel('x [mm]'); title('Escalon de 10 mm con saturacion del driver');
legend('PD lineal (sin limite de tension)', 'PD con saturacion', 'Mejor P con saturacion', 'location', 'southeast');
subplot(2,1,2); plot(t*1e3, uS, 'r', t*1e3, uSP, 'b', 'linewidth', 1.2); grid on; axis([0 800 -30 30]);
xlabel('t [ms]'); ylabel('u [V]'); title('Tension aplicada al motor (saturada en +-24 V)');
guardar_fig(f, 'fig08_escalon_saturacion');

% ---------- (b) Movimiento real: perfil trapezoidal del firmware ----------
d = 20e-3; vmax = E.v_imp; amax = 10;            % 20 mm, 200 mm/s, 10 m/s^2 (A1)
T = 0.14; ref = @(t) perfil_trapezoidal(t, d, vmax, amax);
o  = struct('sat', true, 'coul', true);
o2 = struct('sat', true, 'coul', false);
[t, xPD, uPD] = sim_nl(P, D.C_PD, ref, T, o);
[~, xP,  uP ] = sim_nl(P, D.C_P,  ref, T, o);
[~, xPDs, uPDs] = sim_nl(P, D.C_PD, ref, T, o2);
r = ref(t);
printf('\n=== 8.5 Perfil trapezoidal (20 mm, 200 mm/s, 10 m/s^2) ===\n');
printf('Error maximo de seguimiento: P = %.3f mm | PD = %.3f mm (espec. %.1f mm)\n', ...
       max(abs(r-xP))*1e3, max(abs(r-xPD))*1e3, E.ess_rampa_max*1e3);
printf('  PD solo con saturacion (sin friccion seca): error max = %.3f mm, |u| max = %.1f V\n', ...
       max(abs(r-xPDs))*1e3, max(abs(uPDs)));
printf('Sobrepaso al llegar: P = %.4f mm | PD = %.4f mm\n', max(0,max(xP)-d)*1e3, max(0,max(xPD)-d)*1e3);
printf('Error final por friccion seca (PD): %.2f um (cota teorica (r*Fc+TF)*Ra/(Kt*Kp) = %.2f um)\n', ...
       (d - xPD(end))*1e6, (P.Fc*P.r + P.TF)*P.Ra/(P.Kt*D.Kp)*1e6);
printf('|u| max: P = %.1f V | PD = %.1f V (no satura)\n', max(abs(uP)), max(abs(uPD)));

f = figure('visible','off');
subplot(2,1,1); plot(t*1e3, (r-xP)*1e3, 'b', t*1e3, (r-xPD)*1e3, 'r', t*1e3, (r-xPDs)*1e3, 'g--', 'linewidth', 1.5); grid on; hold on;
plot([0 140], E.ess_rampa_max*1e3*[1 1], 'k--', [0 140], -E.ess_rampa_max*1e3*[1 1], 'k--');
ylabel('e = r - x [mm]'); title('Movimiento de 20 mm con perfil trapezoidal (saturacion + friccion seca)');
legend('Mejor P', 'PD', 'PD sin friccion seca', 'limite +-0,5 mm', 'location', 'northeast');
subplot(2,1,2); plot(t*1e3, uP, 'b', t*1e3, uPD, 'r', 'linewidth', 1.2); grid on;
xlabel('t [ms]'); ylabel('u [V]'); title('Tension aplicada al motor');
guardar_fig(f, 'fig09_trapezoidal');
