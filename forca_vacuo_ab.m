function F = forca_vacuo_ab(t,p,v,ref)
% p e v: translacao e velocidade medidas na junta, em m e m/s.
% ref: centro nominal da esfera na ventosa, velocidade e normal (mundo).
A = [-.100; -.100; -.05563];
B = [ .100; -.100; -.05563];
c = A+p(:);
v = v(:);
ref = ref(:);
massa = .020;
peso = massa*9.80665;
n = ref(7:9)/max(norm(ref(7:9)),1e-12);
erro = ref(1:3)-c;
rel = ref(4:6)-v;
gap = dot(erro,n);
lado = erro-gap*n;
velLado = rel-dot(rel,n)*n;

% Contato unilateral com o tampo, aplicado apenas se a esfera toca a mesa.
F = [0;0;max(0,2500*(-.06063-c(3))-5*v(3))*(c(3)<-.06063)];
for k = 1:2
    centro = A+(k-1)*(B-A);
    xy = c(1:2)-centro(1:2);
    if norm(xy) < .006 && c(3) < centro(3)+peso/2500
        normal = max(0,peso+2500*(centro(3)-c(3))-5*v(3));
        lateral = -80*xy-2*v(1:2);
        lateral = lateral*min(1,.5*normal/max(norm(lateral),1e-12));
        F = F+[lateral;normal];
    end
end

% Sucção nominal reduzida, com aquisição local e perda gradual de vedação.
if t >= 3 && t <= 16 && norm(lado) < .006
    contato = 0;
    if gap < 0
        contato = max(0,-2000*gap-3*dot(rel,n));
    end
    u = max(0,min(1,min((t-5)/.05,(14-t)/.05)));
    selo = max(0,1-max(0,gap)/.003)*max(0,1-norm(lado)/.003);
    suc = 1.7*u*selo;
    cisalhamento = 500*lado+3*velLado;
    cisalhamento = cisalhamento*min(1,.5*suc/max(norm(cisalhamento),1e-12));
    F = F+(suc-contato)*n+cisalhamento;
end
end
