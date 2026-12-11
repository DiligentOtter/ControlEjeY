function guardar_fig(f, nombre)
  % GUARDAR_FIG  Guarda la figura f en ../figuras/<nombre>.png
  d = fullfile(fileparts(mfilename('fullpath')), '..', 'figuras');
  print(f, fullfile(d, [nombre '.png']), '-dpng', '-r130');
end
