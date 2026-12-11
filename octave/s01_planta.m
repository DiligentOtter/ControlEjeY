%% s01_planta.m  -  Análisis de la planta A LAZO ABIERTO (sin controlador)
% Ojo (criterio de la cátedra): acá NO se cierra el lazo. Solo se estudia G(s).
close all; pkg load control;
P = parametros();
G = P.G;

printf('\n=== 4. Modelo de la planta ===\n');
printf('r = %.3f mm | Jeq = %.3e kg m^2 (rotor %.1f %%, cama %.1f %%)\n', ...
       P.r*1e3, P.Jeq, 100*(P.Jm+P.Jp)/P.Jeq, 100*P.m*P.r^2/P.Jeq);
printf('G(s) = X(s)/Va(s) = %.3f / [ s (s + %.2f) ]   [m/V]\n', P.b0, P.a1);

printf('\n=== 5.1 Estabilidad absoluta (polos de G, con pole()) ===\n');
p = pole(G); disp(p.');
printf('Un polo en el origen (integrador) y uno real en %.2f -> marginalmente estable a LA:\n', min(p));
printf('ante una tension constante la posicion crece sin limite (rampa), no es inestable por polos en SPD.\n');

printf('\n=== 5.2 Tipo y polos dominantes ===\n');
printf('Tipo 1 (un polo en s = 0).\n');
printf('Polo dominante: s = 0 (el mas cercano al eje imaginario).\n');
printf('Segundo polo: s = -%.2f -> tau_m = %.0f ms (constante de tiempo electromecanica)\n', P.a1, 1e3/P.a1);
printf('  Ojo: no es un polo rapido frente a ts = 10 ms; la planta se comporta casi como doble integrador.\n');

% --- Respuesta temporal a LA: escalon de tension de 24 V ---
t = linspace(0, 0.7, 2001);
Va = P.Vmax;
x  = Va*step(G, t);                    % posicion [m]
Gv = tf(P.b0, [1 P.a1]);               % V(s)/Va(s)  velocidad de la cama
v  = Va*step(Gv, t);                   % velocidad [m/s]
vss = Va*P.b0/P.a1; a0 = Va*P.b0;
a_sinB = P.Kt*P.Ke/(P.Ra*P.Jeq);       % polo con b_c = 0
vss0 = Va*P.b0/a_sinB;                 % velocidad final si b_c = 0

printf('\n=== 5.3 Respuesta temporal a lazo abierto (Va = %d V) ===\n', Va);
printf('Velocidad final = %.0f mm/s ; aceleracion inicial = %.0f m/s^2\n', vss*1e3, a0);
printf('Alcanza el 98 %% de la velocidad en 4*tau = %.0f ms\n', 4e3/P.a1);

printf('\n=== 5.4 Comparacion con la A1 (no es una verificacion del modelo) ===\n');
printf('A1 (fabricante): v max 500 mm/s, a max 10 m/s^2.\n');
printf('Modelo a 24 V: v final %.0f mm/s (%.1f x la ficha), a inicial %.0f m/s^2 (%.1f x la A1)\n', ...
       vss*1e3, vss/0.5, a0, a0/10);
printf('Ojo: la v final depende de b_c (estimacion sin validar). Con b_c = 0 daria %.0f mm/s,\n', vss0*1e3);
printf('  que coincide con la velocidad en vacio del motor (~6,9 m/s). No es una verificacion.\n');
printf('=> las velocidades y aceleraciones reales las limita el firmware (planificador de\n');
printf('   trayectoria); al motor lo limita la corriente (informe 4.1).\n');

f = figure('visible','off');
subplot(2,1,1); plot(t*1e3, v*1e3, 'b', 'linewidth', 1.5); grid on; hold on;
plot([0 700], vss*1e3*[1 1], 'k--'); plot(1e3/P.a1*[1 1], [0 vss*1e3], 'r:');
ylabel('v(t) [mm/s]'); title('Lazo abierto: escalon de 24 V en la tension del motor');
legend('velocidad', 'v final', sprintf('tau = %.0f ms', 1e3/P.a1), 'location', 'southeast');
subplot(2,1,2); plot(t*1e3, x*1e3, 'b', 'linewidth', 1.5); grid on;
xlabel('t [ms]'); ylabel('x(t) [mm]'); title('Posicion: crece como rampa (tipo 1, sin realimentacion)');
guardar_fig(f, 'fig01_lazo_abierto_escalon');

f = figure('visible','off'); pzmap(G); grid on; title('Polos de G(s) a lazo abierto');
guardar_fig(f, 'fig02_polos_planta');
