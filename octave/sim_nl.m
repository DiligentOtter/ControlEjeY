function [t, x, u] = sim_nl(P, C, ref, T, opc)
  % SIM_NL  Simulacion del lazo cerrado con NO LINEALIDADES (integracion de Euler).
  %   P   : parametros de la planta (parametros(m))
  %   C   : controlador (tf continua), se discretiza con ZOH al paso dt
  %   ref : funcion @(t) referencia de posicion [m]
  %   T   : tiempo final [s]
  %   opc : struct con campos opcionales
  %         .sat  (true)  saturacion de la tension del driver en +-P.Vmax
  %         .coul (false) friccion seca de Coulomb de modulo P.Fc
  %         .Fd   (@(t) 0) fuerza de perturbacion sobre la cama [N] (+ = opuesta a +x)
  %         .dt   (1e-6) paso de integracion [s]
  if nargin < 5, opc = struct(); end
  if ~isfield(opc,'sat'),  opc.sat  = true;  end
  if ~isfield(opc,'coul'), opc.coul = false; end
  if ~isfield(opc,'Fd'),   opc.Fd   = @(t) 0; end
  if ~isfield(opc,'dt'),   opc.dt   = 1e-6; end
  dt = opc.dt; n = round(T/dt) + 1; t = (0:n-1)'*dt;

  Cd = ss(c2d(C, dt, 'zoh')); [Ac, Bc, Cc, Dc] = ssdata(Cd);
  xc = zeros(size(Ac,1), 1);
  kF = P.r^2/P.Jeq;            % fuerza sobre la cama -> aceleracion lineal equivalente [1/kg]

  x = zeros(n,1); v = 0; u = zeros(n,1); xi = 0;
  for k = 1:n
    e  = ref(t(k)) - xi;                        % sensor ideal (Ks = 1)
    uk = Cc*xc + Dc*e;  xc = Ac*xc + Bc*e;
    if opc.sat, uk = max(-P.Vmax, min(P.Vmax, uk)); end
    F = opc.Fd(t(k));
    if opc.coul, F = F + (P.Fc + P.TF/P.r)*tanh(v/1e-4); end   % cama + motor equivalente
    a  = -P.a1*v + P.b0*uk - kF*F;
    v  = v + a*dt;  xi = xi + v*dt;
    x(k) = xi; u(k) = uk;
  end
end
