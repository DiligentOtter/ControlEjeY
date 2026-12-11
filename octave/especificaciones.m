function E = especificaciones()
  % ESPECIFICACIONES  Especificaciones de diseño (justificación en el informe, sección 6).
  E.Mp_max   = 1;        % [%]  sobrepaso máximo ante escalón. Objetivo 0 %; se tolera hasta 1 %
                         %      (10 um en 1 mm, menos que un micropaso de la A1 = 12,5 um)
  E.ts_max   = 10e-3;    % [s]  tiempo de establecimiento al 2 % ante escalón chico
  E.v_imp    = 0.200;    % [m/s] velocidad de impresión de referencia (200 mm/s)
  E.ess_rampa_max = 0.5e-3;   % [m] error de seguimiento máx. a v_imp (0,5 mm)
  E.Kv_min   = E.v_imp/E.ess_rampa_max;   % [1/s] constante de velocidad mínima = 400
end
