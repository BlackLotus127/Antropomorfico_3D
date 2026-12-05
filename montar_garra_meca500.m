function montar_garra_meca500()
% Acrescenta a garra MEGP 25LS a uma copia do modelo com o percurso A-B.
origem = 'Meca500_AB_com_placa';
modelo = 'Meca500_AB_com_garra';
load_system(origem);
arquivo = get_param(origem, 'FileName');
pasta = fileparts(arquivo);
nomeSTEP = 'MEGP 25LS.stp';
step = fullfile(pasta, nomeSTEP);
if ~isfile(step)
    pastaCAD = fileparts(get_param([origem '/Placa STAP01'], 'ExtGeomFileName'));
    step = fullfile(pastaCAD, nomeSTEP);
end
assert(isfile(step), 'Envie MEGP 25LS.stp para a pasta do modelo.');
saida = fullfile(pasta, [modelo '.slx']);
assert(~bdIsLoaded(modelo) && ~isfile(saida), ...
    'Ja existe Meca500_AB_com_garra. Abra a copia existente para simular.');
[ok, detalhe] = copyfile(arquivo, saida);
assert(ok, '%s', detalhe);

try
    load_system(saida);
    adaptador = [modelo '/Placa STAP01'];
    ajusteOriginal = [modelo '/Flange para placa STAP01'];
    pos = get_param(adaptador, 'Position');
    ajuste = [modelo '/Placa para garra'];
    garra = [modelo '/Garra MEGP 25LS'];

    add_block(ajusteOriginal, ajuste, 'Position', pos + [135 0 135 0]);
    set_param(ajuste, 'RotationMethod', 'None', 'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', '[-370.32889 -104.82342 7.395005]', ...
        'TranslationCartesianOffsetUnits', 'mm');
    add_block(adaptador, garra, 'Position', pos + [270 0 270 0]);
    set_param(garra, 'ExtGeomFileName', step, 'UnitType', 'FromFile', ...
        'InertiaType', 'Custom', 'Mass', '0.136', 'MassUnits', 'kg', ...
        'CenterOfMass', '[370.534742 95.980513 9.015820]', 'CenterOfMassUnits', 'mm', ...
        'MomentsOfInertia', '[5.266666e-5 3.689908e-5 7.862680e-5]', ...
        'MomentsOfInertiaUnits', 'kg*m^2', ...
        'ProductsOfInertia', '[-2.029586e-7 1.756927e-7 2.317188e-6]', 'ProductsOfInertiaUnits', 'kg*m^2');

    terminal = get_param(ajusteOriginal, 'PortHandles');
    portasAjuste = get_param(ajuste, 'PortHandles');
    portasGarra = get_param(garra, 'PortHandles');
    % O frame F do ajuste anterior coincide com o frame R da placa.
    add_line(modelo, terminal.RConn(1), portasAjuste.LConn(1), 'autorouting', 'on');
    add_line(modelo, portasAjuste.RConn(1), portasGarra.RConn(1), 'autorouting', 'on');
    set_param(modelo, 'SimulationCommand', 'update');
    save_system(modelo);
catch erro
    if bdIsLoaded(modelo), close_system(modelo, 0); end
    delete(saida);
    rethrow(erro);
end
open_system(modelo);
fprintf('Garra MEGP 25LS instalada na copia. Clique em Run para testar.\n');
end
