%% s07_perturbacion.m  -  Perturbacion: golpe brusco sobre la cama mientras mantiene posicion
% Ejemplo: la boquilla engancha una pieza levantada (warping) o un tiron del cable de la cama.
close all; pkg load control;
P = parametros(); E = especificaciones(); D = disenio();

F0 = 5;                                   % [N] fuerza del golpe
Fd = @(t) F0*(t >= 5e-3 & t < 25e-3);     % pulso de 20 ms
ref = @(t) 0;                             % la cama debe quedarse quieta en x = 0
T = 0.6; o = struct('sat', true, 'Fd', Fd);   % 0,6 s: el retorno tiene la cola de 127 ms
[t, xPD, uPD] = sim_nl(P, D.C_PD, ref, T, o);
[~, xP,  uP ] = sim_nl(P, D.C_P,  ref, T, o);

% Error de regimen ante fuerza constante: el controlador no tiene integrador
% (el integrador de la planta esta DESPUES del punto de entrada de la perturbacion)
eF_PD = F0*P.r*P.Ra/(P.Kt*D.Kp); eF_P = F0*P.r*P.Ra/(P.Kt*D.Kp_P);
printf('\n=== 9.2 Perturbacion: fuerza de %.0f N durante 20 ms ===\n', F0);
printf('Desplazamiento maximo: P = %.1f um | PD = %.1f um\n', max(abs(xP))*1e6, max(abs(xPD))*1e6);
printf('Error mientras dura la fuerza (teorico F*r*Ra/(Kt*Kp)): P = %.1f um | PD = %.1f um\n', eF_P*1e6, eF_PD*1e6);
printf('Al cesar la fuerza la cama vuelve a x = 0 (error final = %.2f um)\n', abs(xPD(end))*1e6);
printf('Referencia: altura de capa tipica 200 um, ancho de linea 420 um, micropaso 12,5 um\n');

f = figure('visible','off');
subplot(2,1,1); plot(t*1e3, xP*1e6, 'b', t*1e3, xPD*1e6, 'r', 'linewidth', 1.5); grid on;
ylabel('x [um]'); title(sprintf('Golpe de %d N sobre la cama (20 ms) con la cama detenida', F0));
legend('Mejor P', 'PD', 'location', 'northeast');
subplot(2,1,2); plot(t*1e3, uP, 'b', t*1e3, uPD, 'r', 'linewidth', 1.2); grid on;
xlabel('t [ms]'); ylabel('u [V]');
guardar_fig(f, 'fig13_perturbacion');
