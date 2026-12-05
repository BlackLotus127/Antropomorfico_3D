function testar_percurso_meca500()
origem = 'Meca500_6GL';
modelo = 'Meca500_percurso_AB';
load_system(origem);
arquivo = get_param(origem, 'FileName');
saida = fullfile(fileparts(arquivo), [modelo '.slx']);
assert(~bdIsLoaded(modelo) && ~isfile(saida), ...
    'Ja existe Meca500_percurso_AB. Abra a copia existente.');
[ok, detalhe] = copyfile(arquivo, saida);
assert(ok, '%s', detalhe);
try
    load_system(saida);
    tempos = [0 2 3 5 6 8];
    poses = deg2rad([0 0 0 0 0 0; ...
        -15 10 -10 5 10 0; -15 10 -10 5 10 0; ...
         15 15 -15 -5 15 15; 15 15 -15 -5 15 15; 0 0 0 0 0 0]);
    tempo = (0:0.01:8).';
    q = zeros(numel(tempo), 6);
    for k = 1:numel(tempos)-1
        trecho = tempo >= tempos(k) & tempo <= tempos(k+1);
        u = (tempo(trecho)-tempos(k))/(tempos(k+1)-tempos(k));
        s = 10*u.^3 - 15*u.^4 + 6*u.^5;
        q(trecho,:) = poses(k,:) + s*(poses(k+1,:)-poses(k,:));
    end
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
    set_param(modelo, 'StopTime', '8');
    set_param(modelo, 'SimulationCommand', 'update');
    save_system(modelo);
catch erro
    if bdIsLoaded(modelo), close_system(modelo, 0); end
    delete(saida);
    rethrow(erro);
end
open_system(modelo);
end
