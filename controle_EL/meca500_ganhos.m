function [Kp, Kd, wn] = meca500_ganhos(ts, criterio, zeta)
% MECA500_GANHOS  Calculo automatico dos ganhos do torque computado.
%
% Com tau_c = M[ddq_d + Kd*de + Kp*e] + H1 + H2 + D + G - Qext, o erro de
% cada junta obedece   dde + Kd*de + Kp*e = 0   (quadro de 04/11), que e o
% oscilador  x'' + 2*zeta*wn*x' + wn^2*x = 0. Logo
%     Kp = wn^2,   Kd = 2*zeta*wn.
% wn e escolhido para que, partindo de e(0)=e0 e de(0)=0, o erro fique
% dentro da faixa "criterio" (0.02 = 2% ou 0.05 = 5%) de e0 a partir do
% tempo de acomodacao ts. O tempo adimensional x = wn*ts e obtido
% numericamente da resposta exata (valido para qualquer zeta > 0).
%
% Exemplo: [Kp,Kd] = meca500_ganhos(0.5, 0.02, 1)  -> wn = 11.67 rad/s
if nargin < 3, zeta = 1; end
assert(ts > 0 && criterio > 0 && criterio < 1 && zeta > 0, 'Parametros invalidos.');
x = tempo_adimensional(criterio, zeta);   % x = wn*ts
wn = x/ts;
Kp = wn^2*ones(6,1);
Kd = 2*zeta*wn*ones(6,1);
end

function x = tempo_adimensional(crit, zeta)
% Resposta livre normalizada (wn = 1): e(t) com e(0)=1, de(0)=0.
tt = linspace(0, 60/zeta + 60, 200000);
if abs(zeta-1) < 1e-9
    e = (1 + tt).*exp(-tt);
elseif zeta < 1
    wd = sqrt(1-zeta^2);
    e = exp(-zeta*tt).*(cos(wd*tt) + zeta/wd*sin(wd*tt));
else
    r1 = -zeta + sqrt(zeta^2-1); r2 = -zeta - sqrt(zeta^2-1);
    e = (r2*exp(r1*tt) - r1*exp(r2*tt))/(r2 - r1);
end
fora = find(abs(e) > crit, 1, 'last');
x = tt(min(fora+1, numel(tt)));
end
