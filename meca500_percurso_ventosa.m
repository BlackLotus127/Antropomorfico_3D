function [tempo,q] = meca500_percurso_ventosa()
% Ensaio do ciclo A-B com movimento prescrito e CAD da ferramenta.
% As colunas de q sao J1 a J6, em radianos.
meca500_projeto(0);
origem = 'Meca500_braco_6GL';
modelo = 'Meca500_ciclo_ventosa';
arquivo = get_param(origem,'FileName');
saida = fullfile(fileparts(arquivo),[modelo '.slx']);

step = fullfile(fileparts(mfilename('fullpath')), 'ferramenta_vacuo_meca500.step');
assert(isfile(step), 'Coloque ferramenta_vacuo_meca500.step na mesma pasta deste script.');
[tempo,q] = referencias();
if isfile(saida)
    open_system(saida);
    return
end
assert(~bdIsLoaded(modelo), 'Feche a outra copia do modelo de ciclo.');
[ok,detalhe] = copyfile(arquivo,saida);
assert(ok,'%s',detalhe);
try
    load_system(saida);
    mw = get_param(modelo, 'ModelWorkspace');
    for j = 1:6
        nome = sprintf('Comando J%d',j);
        if j == 1, nome = 'Sine Wave'; end
        bloco = [modelo '/' nome];
        portas = get_param(bloco, 'PortHandles');
        linha = get_param(portas.Outport(1), 'Line');
        destino = get_param(linha, 'DstPortHandle');
        assert(isscalar(destino) && destino > 0, 'Conexao inesperada em %s.', nome);
        pos = get_param(bloco, 'Position');
        variavel = sprintf('trajJ%d',j);
        assignin(mw, variavel, [tempo q(:,j)]);
        delete_line(linha);
        delete_block(bloco);
        novo = [modelo '/Trajetoria J' num2str(j)];
        add_block('simulink/Sources/From Workspace', novo, 'Position', pos, ...
            'VariableName', variavel, 'Interpolate', 'on');
        portas = get_param(novo, 'PortHandles');
        assert(get_param(destino, 'Line') == -1, ...
            'A entrada do conversor ainda esta conectada em J%d.', j);
        add_line(modelo, portas.Outport(1), destino, 'autorouting', 'on');
    end
    inserir_ferramenta(modelo,step);
    set_param(modelo, 'StopTime', num2str(tempo(end)));
    set_param(modelo, 'SimulationCommand', 'update');
    save_system(modelo);
catch erro
    if bdIsLoaded(modelo), close_system(modelo, 0); end
    delete(saida);
    rethrow(erro);
end
open_system(modelo);
end

function inserir_ferramenta(modelo,step)
flange = [modelo '/Origem R do link 6'];
ajuste = [modelo '/Centro da face da flange'];
ferramenta = [modelo '/Ferramenta a vacuo'];
pos = get_param(flange,'Position');
add_block([modelo '/Segundo ajuste'],ajuste,'Position',pos+[105 0 105 0]);
set_param(ajuste,'RotationMethod','None','TranslationMethod','Cartesian', ...
    'TranslationCartesianOffset','[76.3536 -51.5490 169.5923]', ...
    'TranslationCartesianOffsetUnits','mm');
add_block(flange,ferramenta,'Position',pos+[225 0 225 0]);
% Inercia estimada no CAD: aluminio no suporte, aco no passa-painel
% e massa nominal de 6,5 g para a ventosa. Sem mangueira nem conexao.
set_param(ferramenta,'ExtGeomFileName',step,'UnitType','FromFile', ...
    'InertiaType','Custom','Mass','0.091377754','MassUnits','kg', ...
    'CenterOfMass','[0 0.00117546 30.700158]','CenterOfMassUnits','mm', ...
    'MomentsOfInertia','[2.473295e-5 2.990602e-5 1.194105e-5]', ...
    'MomentsOfInertiaUnits','kg*m^2', ...
    'ProductsOfInertia','[-3.264116e-9 0 0]','ProductsOfInertiaUnits','kg*m^2');
anterior = get_param([modelo '/J6 para Link 6'],'PortHandles');
a = get_param(ajuste,'PortHandles');
f = get_param(ferramenta,'PortHandles');
add_line(modelo,anterior.RConn(1),a.LConn(1),'autorouting','on');
add_line(modelo,a.RConn(1),f.RConn(1),'autorouting','on');
end

function [tempo,q] = referencias()
% Solucoes de cinemática inversa ao longo de seis trechos cartesianos.
% A: [-100 -100 20] mm e B: [100 -100 0] mm (alturas de apoio).
% Caixa virtual de 30 mm e ponta a 80 mm da flange.
graus = [
    -40.1835810 5.8900494 -9.9148918 -0.0000000 94.0248424 -5.1835810
    -40.1835810 5.3840284 -7.8906409 0.0000000 92.5066125 -5.1835810
    -40.1835810 4.9208638 -5.9329922 -0.0000000 91.0121284 -5.1835810
    -40.1835810 4.4982793 -4.0366629 -0.0000000 89.5383836 -5.1835810
    -40.1835810 4.1143725 -2.1971306 -0.0000000 88.0827581 -5.1835810
    -40.1835810 3.7675486 -0.4104965 -0.0000000 86.6429479 -5.1835810
    -40.1835810 3.4564689 1.3266208 0.0000000 85.2169103 -5.1835810
    -40.1835810 3.1800105 3.0171685 -0.0000000 83.8028210 -5.1835810
    -40.1835810 2.9372333 4.6637267 -0.0000000 82.3990400 -5.1835810
    -40.1835810 2.7273545 6.2685616 0.0000000 81.0040839 -5.1835810
    -40.1835810 2.5497263 7.8336694 0.0000000 79.6166044 -5.1835810
    -40.1835810 2.7273544 6.2685616 -0.0000000 81.0040839 -5.1835810
    -40.1835810 2.9372333 4.6637267 -0.0000000 82.3990400 -5.1835810
    -40.1835810 3.1800105 3.0171685 0.0000000 83.8028210 -5.1835810
    -40.1835810 3.4564689 1.3266208 -0.0000000 85.2169103 -5.1835810
    -40.1835810 3.7675486 -0.4104965 0.0000000 86.6429479 -5.1835810
    -40.1835810 4.1143725 -2.1971306 -0.0000000 88.0827581 -5.1835810
    -40.1835810 4.4982793 -4.0366629 -0.0000000 89.5383836 -5.1835810
    -40.1835810 4.9208638 -5.9329922 -0.0000000 91.0121284 -5.1835810
    -40.1835810 5.3840284 -7.8906409 -0.0000000 92.5066125 -5.1835810
    -40.1835810 5.8900494 -9.9148918 -0.0000000 94.0248424 -5.1835810
    -36.4167518 4.8176408 -9.2053373 1.4967062 94.5408133 -5.8002458
    -32.4883947 4.1273520 -8.9088390 2.9926899 95.1138523 -6.2302283
    -28.4393140 3.8265894 -9.0176798 4.4893550 95.7183943 -6.5123374
    -24.3186274 3.9222937 -9.5324201 5.9877255 96.3427013 -6.6946165
    -20.1802502 4.4204217 -10.4620410 7.4883128 96.9900886 -6.8292652
    -16.0785396 5.3261734 -11.8248191 8.9912545 97.6793399 -6.9666145
    -12.0638977 6.6451281 -13.6501683 10.4966880 98.4443667 -7.1490026
    -8.1791419 8.3855160 -15.9820038 12.0053512 99.3335821 -7.4053277
    -4.4572031 10.5620792 -18.8848019 13.5195393 100.4099367 -7.7465916
    -0.9203188 13.2026276 -22.4549544 15.0448180 101.7532819 -8.1619036
    3.9697865 11.7323527 -20.3251209 13.5124312 100.8049692 -8.2430428
    9.0508744 10.6529715 -18.6946198 11.9991999 99.9276415 -8.0682484
    14.2679718 9.9709750 -17.5440009 10.4967531 99.1235828 -7.7036743
    19.5562703 9.6914668 -16.8618149 8.9989623 98.3994725 -7.2222425
    24.8455463 9.8157305 -16.6420024 7.5019650 97.7646936 -6.7004329
    30.0656393 10.3400858 -16.8825634 6.0038623 97.2300401 -6.2138423
    35.1519214 11.2559848 -17.5851781 4.5041654 96.8068753 -5.8326125
    40.0496918 12.5512434 -18.7556951 3.0031851 96.5068590 -5.6177799
    44.7168018 14.2122360 -20.4055824 1.5015560 96.3423666 -5.6192539
    49.1243625 16.2269332 -22.5546908 -0.0000000 96.3277576 -5.8756375
    49.1243625 15.1930228 -18.7319308 0.0000000 93.5389080 -5.8756375
    49.1243625 14.3214380 -15.1884869 0.0000000 90.8670490 -5.8756375
    49.1243625 13.5905846 -11.8777247 0.0000000 88.2871401 -5.8756375
    49.1243625 12.9850536 -8.7657806 0.0000000 85.7807271 -5.8756375
    49.1243625 12.4935398 -5.8272643 0.0000000 83.3337246 -5.8756375
    49.1243625 12.1075854 -3.0426676 0.0000000 80.9350822 -5.8756375
    49.1243625 11.8207782 -0.3967184 0.0000000 78.5759402 -5.8756375
    49.1243625 11.6282176 2.1227097 -0.0000000 76.2490727 -5.8756375
    49.1243625 11.5261445 4.5253460 0.0000000 73.9485096 -5.8756375
    49.1243625 11.5116761 6.8190511 -0.0000000 71.6692728 -5.8756375
    49.1243625 11.5261445 4.5253460 0.0000000 73.9485096 -5.8756375
    49.1243625 11.6282176 2.1227097 0.0000000 76.2490727 -5.8756375
    49.1243625 11.8207782 -0.3967184 -0.0000000 78.5759402 -5.8756375
    49.1243625 12.1075854 -3.0426676 -0.0000000 80.9350822 -5.8756375
    49.1243625 12.4935398 -5.8272643 -0.0000000 83.3337246 -5.8756375
    49.1243625 12.9850536 -8.7657806 -0.0000000 85.7807271 -5.8756375
    49.1243625 13.5905846 -11.8777247 -0.0000000 88.2871401 -5.8756375
    49.1243625 14.3214380 -15.1884869 -0.0000000 90.8670490 -5.8756375
    49.1243625 15.1930228 -18.7319308 -0.0000000 93.5389080 -5.8756375
    49.1243625 16.2269332 -22.5546908 0.0000000 96.3277576 -5.8756375
];
% Segmentos: repouso, descida A, pega, subida A, transporte em dois
% trechos, descida B, solta, subida B, retorno ao repouso.
tempos = [0 3 4.5 5.5 7 9.5 12 13.5 14.5 16 19];
indices = [0 1; 1 11; 11 11; 11 21; 21 31; 31 41; ...
    41 51; 51 51; 51 61; 61 0];
tempo = (0:0.01:tempos(end)).';
q = zeros(numel(tempo),6);
for k = 1:size(indices,1)
    dentro = tempo >= tempos(k) & tempo <= tempos(k+1);
    u = (tempo(dentro)-tempos(k))/(tempos(k+1)-tempos(k));
    s = 10*u.^3-15*u.^4+6*u.^5;
    a = indices(k,1);
    b = indices(k,2);
    if a == 0
        q(dentro,:) = s*graus(b,:);
    elseif b == 0
        q(dentro,:) = (1-s)*graus(a,:);
    elseif a == b
        q(dentro,:) = repmat(graus(a,:),nnz(dentro),1);
    else
        q(dentro,:) = interp1(linspace(0,1,b-a+1),graus(a:b,:),s,'pchip');
    end
end
assert(all(q >= [-175 -70 -135 -170 -115 -36000] & ...
           q <= [175 90 70 170 115 36000],'all'), 'Limite de posicao excedido.');
assert(all(abs(diff(q)./diff(tempo)) <= [225 225 225 350 350 500],'all'), ...
    'Limite de velocidade excedido.');
q = deg2rad(q);
end
