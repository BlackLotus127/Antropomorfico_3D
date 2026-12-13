function A = meca500_dh_A(q, linha) %#codegen
% MECA500_DH_A  Matriz A_i de Denavit-Hartenberg (Niku, Cap. 2):
%   A = Rot(z,theta)*Trans(0,0,d)*Trans(a,0,0)*Rot(x,alpha), theta = q + offset
% linha = [d a alpha offset]
d = linha(1); a = linha(2); al = linha(3);
th = q + linha(4);
ct = cos(th); st = sin(th); ca = cos(al); sa = sin(al);
A = [ct, -st*ca,  st*sa, a*ct;
     st,  ct*ca, -ct*sa, a*st;
     0,   sa,     ca,    d;
     0,   0,      0,     1];
end
