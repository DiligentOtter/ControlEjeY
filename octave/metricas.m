function M = metricas(t, y, yfin)
  % METRICAS  Sobrepaso [%], tiempo de establecimiento al 2 % [s] y
  % tiempo de subida 10-90 % [s] medidos sobre la respuesta simulada.
  M.Mp = max(0, (max(y) - yfin)/abs(yfin)*100);
  fuera = find(abs(y - yfin) > 0.02*abs(yfin));
  if isempty(fuera)
    M.ts = 0;
  elseif fuera(end) == numel(t)
    M.ts = NaN;              % no se establece dentro de la ventana simulada
  else
    M.ts = t(fuera(end)+1);
  end
  i10 = find(y >= 0.1*yfin, 1); i90 = find(y >= 0.9*yfin, 1);
  if isempty(i10) || isempty(i90), M.tr = NaN; else, M.tr = t(i90) - t(i10); end
end
