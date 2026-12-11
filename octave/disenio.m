function D = disenio()
  % DISENIO  Controladores diseñados (s02 y s03). Se diseñan SIEMPRE con la planta nominal.
  P = parametros(); E = especificaciones();
  % --- Mejor P sin sobrepaso: polos dobles en -a1/2 (amortiguamiento critico) ---
  D.Kp_P = (P.a1/2)^2 / P.b0;                 % [V/m]
  D.C_P  = tf(D.Kp_P, 1);
  % --- PD por cancelacion del polo -a1 ---
  D.Td  = 1/P.a1;                             % [s]  cero del PD en s = -a1
  D.N   = 500;                                % filtro derivativo: polo en -N*a1
                                              % (reales: N >= 4*Kv*Td = 254; se elige 500)
  D.Kv  = 500;                                % [1/s] elegido (>= 400 con 25 % de margen)
  D.Kp  = D.Kv*P.a1/P.b0;                     % [V/m]
  D.C_PD = tf(D.Kp*[D.Td 1], [D.Td/D.N 1]);   % PD real (con filtro)
  D.C_PDideal = tf(D.Kp*[D.Td 1], 1);         % PD ideal (solo para el LdR teorico)
end
