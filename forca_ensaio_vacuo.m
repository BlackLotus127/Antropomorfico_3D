function F = forca_ensaio_vacuo(t, z, v, zVentosa)
% z e v: deslocamento vertical da esfera a partir do repouso e velocidade.
% Metros, segundos, newtons. A gravidade e aplicada pelo Multibody.
massa = 0.020;
zTopo = -0.03063 + z;
folga = zVentosa-zTopo;

% Mola amortecida unilateral. A pequena compressao inicial equilibra o peso.
kApoio = 2500;
compressao = massa*9.80665/kApoio-z;
apoio = 0;
if compressao > 0
    apoio = max(0,kApoio*compressao-5*v);
end

% Contato axial com a ventosa, quando ela se aproxima da esfera em A.
contato = 0;
if t >= 3 && folga < 0
    contato = max(0,2000*(-folga)+3*v);
end

% 6.8 N a 60 kPa em plano. 25% dessa capacidade e uma hipotese do ensaio.
% A janela de folga aproxima a perda de vedacao. O vacuo tem rampa de 50 ms.
vacuo = max(0,min(1,min((t-5)/0.05,(7.25-t)/0.05)));
vedacao = max(0,min(1,1-max(0,folga)/0.003));
succao = 0.25*6.8*vacuo*vedacao;
F = apoio+succao-contato;
end
