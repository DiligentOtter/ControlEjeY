function leyenda_ldr(hm, nombre_marca)
  % LEYENDA_LDR  Pone en castellano la leyenda de rlocus y agrega la marca hm.
  nombres = {'asymptotes', 'locus', 'open loop poles', 'zeros'};
  textos  = {'asintotas', 'lugar de raices', 'polos de lazo abierto', 'ceros'};
  h = []; t = {};
  for k = 1:numel(nombres)
    hk = findobj(gca, 'displayname', nombres{k});
    if ~isempty(hk)
      h(end+1) = hk(1); t{end+1} = textos{k};
    end
  end
  h(end+1) = hm(1); t{end+1} = nombre_marca;
  legend(h, t, 'location', 'northwest');
end
