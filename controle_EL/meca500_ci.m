function [q, ok] = meca500_ci(T0T, P, qref) %#codegen
% MECA500_CI  Cinematica inversa analitica do Meca500 (punho esferico).
%
%   [q, ok] = meca500_ci(T0T, P, qref)
%   T0T  : pose desejada da ponta da ferramenta em {0}
%   qref : configuracao de referencia (continuidade de q1, q4 e q6)
%   ok   : false se a pose estiver fora do alcance ou dos limites
%
% Desacoplamento (Niku, Cap. 2):
%  1) 0T_6 = 0T_T * inv(6T_T);  centro do punho p_c = p_6 - d6*z_6
%  2) q1 = atan2(p_cy, p_cx)  (ou +pi para o ramo "ombro para tras")
%  3) No plano do braco, com r = distancia horizontal e s = altura acima de J2:
%        r = a2*s2 + d4*c23 + a3*s23
%        s = a2*c2 - d4*s23 + a3*c23
%     Somando os quadrados: A*cos(q3) + B*sin(q3) = C, com
%        A = 2*a2*a3,  B = -2*a2*d4,  C = r^2 + s^2 - a2^2 - a3^2 - d4^2
%     q3 = atan2(B,A) +/- acos( C/sqrt(A^2+B^2) )
%     q2 = atan2(k1*r - k2*s, k2*r + k1*s),  k1 = a2 - d4*s3 + a3*c3, k2 = d4*c3 + a3*s3
%  4) Orientacao: 3R_6 = (0R_3)' * 0R_6 = Rz(q4)Rx(90)Rz(q5)Rx(-90)Rz(q6), logo
%        r13 = -c4*s5, r23 = -s4*s5, r33 = c5, r31 = s5*c6, r32 = -s5*s6
%     q5 = atan2(+/-sqrt(r13^2+r23^2), r33)
%     q4 = atan2(-r23/s5, -r13/s5),   q6 = atan2(-r32/s5, r31/s5)
q = zeros(6,1);
ok = true;
d1 = P.dh(1,1); a2 = P.dh(2,2); a3 = P.dh(3,2); d4 = P.dh(4,1); d6 = P.dh(6,1);

T06 = T0T/P.T_6T;
pc  = T06(1:3,4) - d6*T06(1:3,3);

% --- q1
if P.ramo(1) >= 0
    q(1) = atan2(pc(2), pc(1));
else
    q(1) = atan2(-pc(2), -pc(1));
end
q(1) = mais_proximo(q(1), qref(1));
r = cos(q(1))*pc(1) + sin(q(1))*pc(2);
s = pc(3) - d1;

% --- q3 (A cos + B sen = C)
A = 2*a2*a3; B = -2*a2*d4; C = r^2 + s^2 - a2^2 - a3^2 - d4^2;
c = C/sqrt(A^2 + B^2);
if abs(c) > 1
    ok = false;
    c = max(-1, min(1, c));
end
q(3) = atan2(B, A) + sign_ramo(P.ramo(2))*acos(c);
q(3) = atan2(sin(q(3)), cos(q(3)));

% --- q2
s3 = sin(q(3)); c3 = cos(q(3));
k1 = a2 - d4*s3 + a3*c3;
k2 = d4*c3 + a3*s3;
q(2) = atan2(k1*r - k2*s, k2*r + k1*s);

% --- punho
[~, T0i] = meca500_cd([q(1); q(2); q(3); 0; 0; 0], P);
R36 = T0i(1:3,1:3,4).' * T06(1:3,1:3);
s5 = sqrt(R36(1,3)^2 + R36(2,3)^2);
if s5 < 1e-6
    % Singularidade do punho (z4 // z6): so q4+q6 e definido.
    q(5) = 0;
    q(4) = qref(4);
    q(6) = atan2(R36(2,1), R36(1,1)) - q(4);
else
    sg = sign_ramo(P.ramo(3));
    q(5) = atan2(sg*s5, R36(3,3));
    q(4) = atan2(-sg*R36(2,3), -sg*R36(1,3));
    q(6) = atan2(-sg*R36(3,2),  sg*R36(3,1));
end
q(4) = mais_proximo(q(4), qref(4));
q(6) = mais_proximo(q(6), qref(6));

if any(q < P.qmin - 1e-9) || any(q > P.qmax + 1e-9)
    ok = false;
end
end

function s = sign_ramo(x)
if x >= 0, s = 1; else, s = -1; end
end

function a = mais_proximo(a, ref)
% Escolhe o representante a + 2*k*pi mais proximo de ref (continuidade).
a = a + 2*pi*round((ref - a)/(2*pi));
end
