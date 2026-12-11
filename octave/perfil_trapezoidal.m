function r = perfil_trapezoidal(t, d, vmax, amax)
  % PERFIL_TRAPEZOIDAL  Referencia de posicion como la genera el firmware de la impresora:
  % acelera a amax, crucero a vmax, frena a amax, hasta recorrer d [m].
  ta = vmax/amax; da = 0.5*amax*ta^2;
  if 2*da > d, ta = sqrt(d/amax); vmax = amax*ta; da = d/2; end
  tc = (d - 2*da)/vmax; tf = 2*ta + tc;
  r = zeros(size(t));
  for k = 1:numel(t)
    tk = t(k);
    if tk <= 0, r(k) = 0;
    elseif tk < ta, r(k) = 0.5*amax*tk^2;
    elseif tk < ta+tc, r(k) = da + vmax*(tk-ta);
    elseif tk < tf, tt = tf-tk; r(k) = d - 0.5*amax*tt^2;
    else r(k) = d; end
  end
end
