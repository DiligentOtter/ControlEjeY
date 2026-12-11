%% s06_robustez_masa.m  -  ¿Que pasa si cambia la masa de la cama? (controlador FIJO, diseñado para 1,0 kg)
close all; pkg load control;
P = parametros(); E = especificaciones(); D = disenio();
masas = [0.8 1.0 1.3];  col = {'b', 'k', 'r'};
A = 1e-3; sn = {'NO', 'SI'};
t  = linspace(0, 20e-3, 8001)';
tr = linspace(0, 1, 100001)';   % 1 s: la cola del dipolo (tau = 127 ms) tiene que extinguirse
tb = linspace(0, 0.5, 50001)';  % barrido: con masas grandes el pico llega despues de 20 ms

printf('\n=== 9. Robustez ante cambio de masa (PD fijo: cero en %.2f, Kp = %.0f V/m) ===\n', -P.a1, D.Kp);
printf(' m [kg]  polo planta  Kv [1/s]  polos LC                    Mp [%%]  ts [ms]  e_rampa [mm]  cumple\n');
f1 = figure('visible','off'); f2 = figure('visible','off');
for i = 1:numel(masas)
  Pm = parametros(masas(i));
  T  = feedback(D.C_PD*Pm.G, 1);
  pc = pole(T);
  y  = A*step(T, t);   M = metricas(t, y, A);
  e  = E.v_imp*tr - lsim(T, E.v_imp*tr, tr);
  Kv = D.Kp*Pm.b0/Pm.a1;
  ok = (M.Mp <= E.Mp_max) && (M.ts <= E.ts_max) && (e(end) <= E.ess_rampa_max);
  printf('  %.1f    %8.2f    %6.0f   %s   %6.2f  %6.2f    %6.3f      %s\n', masas(i), -Pm.a1, Kv, ...
         sprintf('%9.0f ', sort(real(pc))'), M.Mp, M.ts*1e3, e(end)*1e3, sn{ok+1});
  set(0,'currentfigure',f1); plot(t*1e3, y*1e3, col{i}, 'linewidth', 1.5); hold on;
  e_pico(i) = max(e);
  j = 1:50:numel(tr);   % se grafica 1 de cada 50 puntos
  set(0,'currentfigure',f2); plot(tr(j)*1e3, e(j)*1e3, col{i}, 'linewidth', 1.5); hold on;
end
set(0,'currentfigure',f1); grid on; plot([0 20], A*1e3*[0.98 0.98], 'k:'); xlabel('t [ms]'); ylabel('x [mm]');
title('Escalon de 1 mm con distintas masas de cama (mismo PD)');
legend('m = 0,8 kg', 'm = 1,0 kg (nominal)', 'm = 1,3 kg', 'location', 'southeast');
guardar_fig(f1, 'fig10_robustez_escalon');
set(0,'currentfigure',f2); grid on; plot([0 1000], E.ess_rampa_max*1e3*[1 1], 'k--'); xlabel('t [ms]'); ylabel('e [mm]');
title('Error ante rampa de 200 mm/s con distintas masas');
legend('m = 0,8 kg', 'm = 1,0 kg (nominal)', 'm = 1,3 kg', 'limite', 'location', 'southeast');
guardar_fig(f2, 'fig11_robustez_rampa');

printf('Pico transitorio del error de rampa (dipolo): %s mm  (m = 0,8 / 1,0 / 1,3 kg)\n', sprintf('%.3f ', e_pico*1e3));
printf('\nAl cambiar m la cancelacion deja de ser exacta: el cero queda en %.2f y el polo se mueve.\n', -P.a1);
printf('Aparece un par polo-cero cercano (dipolo) que agrega una "cola" lenta en la respuesta.\n');

function s = sn{ok+1}
  if ok, s = 'SI'; else, s = 'NO'; end
end

% ---------- Barrido: hasta que masa se sigue cumpliendo? ----------
mm = 0.5:0.01:3.0; Mp = zeros(size(mm)); ts = Mp;
for i = 1:numel(mm)
  Pm = parametros(mm(i)); y = A*step(feedback(D.C_PD*Pm.G, 1), tb);
  M = metricas(tb, y, A); Mp(i) = M.Mp; ts(i) = M.ts;
end
ok = (Mp <= E.Mp_max) & (ts <= E.ts_max);
printf('\nBarrido de masa 0,5 a 3,0 kg: cumple todas las especificaciones para m entre %.2f y %.2f kg\n', ...
       min(mm(ok)), max(mm(ok)));
printf('Kv no depende de la masa (Kv = Kp*r*Kt/(Ra*B + Kt*Ke)) -> el error de rampa es el mismo para cualquier m.\n');
f = figure('visible','off');
subplot(2,1,1); plot(mm, Mp, 'r', 'linewidth', 1.5); grid on; hold on; plot([0.5 3], E.Mp_max*[1 1], 'k--');
ylabel('Mp [%]'); title('Barrido de masa de la cama (PD fijo)');
subplot(2,1,2); plot(mm, ts*1e3, 'b', 'linewidth', 1.5); grid on; hold on; plot([0.5 3], E.ts_max*1e3*[1 1], 'k--');
xlabel('m [kg]'); ylabel('ts (2 %) [ms]');
guardar_fig(f, 'fig12_barrido_masa');
