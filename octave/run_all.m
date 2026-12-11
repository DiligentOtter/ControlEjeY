%% run_all.m  -  Corre todo el TFI en orden y regenera las figuras en ../figuras
% Requiere: Octave >= 6 y el paquete control  (pkg install -forge control)
scripts = {'s01_planta', 's02_diseno_P', 's03_diseno_PD', 's04_resultados', ...
           's05_no_linealidades', 's06_robustez_masa', 's07_perturbacion'};
for k = 1:numel(scripts)
  printf('\n################ %s ################\n', scripts{k});
  run([scripts{k} '.m']);
end
