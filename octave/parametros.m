function P = parametros(m)
  % PARAMETROS  Supuestos físicos del eje Y (cama) de la Bambu Lab A1.
  %   P = parametros()   -> masa nominal de la cama (1,0 kg)
  %   P = parametros(m)  -> misma máquina con otra masa móvil m [kg]
  %
  % Motor: Portescap 25GST2R82-216P.1 (servo DC con escobillas, 24 V).
  % Los parámetros del motor salen de la hoja de datos (ver informe, sección 3.1);
  % la carga (m, r, Jp, B) es estimación propia. Se desprecia la inductancia La.

  if nargin < 1
    m = 1.0;                 % [kg] masa móvil nominal (cama + chapa PEI + carro)
  end

  % --- Transmisión: polea GT2 de 20 dientes ---
  P.paso_correa = 2e-3;      % [m]  paso de la correa GT2
  P.z_polea     = 20;        % [-]  dientes de la polea
  P.r = P.paso_correa*P.z_polea/(2*pi);   % [m] radio primitivo = 6,366 mm

  % --- Motor (Portescap 25GST2R82-216P.1, hoja de datos) ---
  P.Jm = 1.0e-6;            % [kg m^2] inercia del rotor (10 g cm^2)
  P.Jp = 0.3e-6;            % [kg m^2] inercia de la polea (aluminio, d=12,7 mm)
  P.Kt = 0.022;             % [N m/A]  constante de torque (kM = 22 mN m/A)
  P.Ke = 0.022;             % [V s/rad] constante de f.c.e.m. (= Kt en SI)
  P.Ra = 3.3;               % [ohm]    resistencia de armadura
  P.La = 0.10e-3;           % [H]      inductancia (se desprecia en el modelo)
  P.TF = 1.54e-3;           % [N m]    fricción de cojinetes y escobillas
  P.bc = 4.5;               % [N s/m]  fricción viscosa de la cama (estimación propia)
  P.B  = P.bc*P.r^2;        % [N m s/rad] fricción viscosa reflejada al eje

  % --- Carga ---
  P.m   = m;                 % [kg] masa móvil
  P.Jeq = P.Jm + P.Jp + m*P.r^2;            % [kg m^2] inercia reflejada al eje

  % --- Driver / señales ---
  P.Vmax = 24;               % [V] tensión de alimentación del driver (saturación)
  P.Ks   = 1;                % [V/m] ganancia del sensor+acondicionador (realim. unitaria
                             %       en unidades de posición, ver informe 3.3)
  P.Fc   = 2.0;              % [N] fricción seca (Coulomb) estimada de la cama

  % --- Función de transferencia X(s)/Va(s) [m/V] ---
  %   Jeq*w' = Kt*i - B*w ;  i = (Va - Ke*w)/Ra ;  x = r*theta
  %   X/Va = (r*Kt/(Ra*Jeq)) / ( s (s + (B + Kt*Ke/Ra)/Jeq) )
  P.b0 = P.r*P.Kt/(P.Ra*P.Jeq);              % [m/(V s^2)]
  P.a1 = (P.B + P.Kt*P.Ke/P.Ra)/P.Jeq;       % [1/s]
  P.G  = tf(P.b0, [1 P.a1 0]);
end
