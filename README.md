# Meca500 R4 antropomórfico no Simulink

Modelo de seis eixos do Meca500 R4 com a garra MEGP 25LS. O projeto inclui um percurso A–B com movimento prescrito e um ensaio separado de fechamento dos dedos em torno de uma caixa fixa.

## Abrir no MATLAB Online

Para recriar os SLX intermediários, baixe o ZIP completo do repositório e extraia os arquivos na mesma pasta do MATLAB Drive. Abra essa pasta no MATLAB Online e execute:

```matlab
reconstruir_meca500
```

O comando reaproveita os modelos que já existem nessa pasta e gera os que faltam. Se uma etapa falhar, os arquivos das etapas concluídas continuam disponíveis.

### Execução por etapa

Envie os arquivos da raiz para uma mesma pasta do MATLAB Drive. Abra essa pasta no MATLAB Online com Simulink e Simscape Multibody. O modelo inicial usa caminhos absolutos do MATLAB Drive. Se os arquivos estiverem em outra pasta, atualize os dois blocos File Solid uma vez pela Command Window:

```matlab
load_system('Meca500_J1')
set_param('Meca500_J1/Origem R do link 0', 'ExtGeomFileName', ...
    fullfile(pwd, 'Link 0 (Base).stp'))
set_param('Meca500_J1/Origem R do link 1', 'ExtGeomFileName', ...
    fullfile(pwd, 'Link 1.stp'))
save_system('Meca500_J1')
```

Na mesma pasta, execute os comandos na ordem abaixo. Cada comando cria um novo arquivo SLX a partir da etapa anterior.

```matlab
montar_meca500_completo
testar_percurso_meca500
montar_placa_meca500
montar_garra_meca500
montar_teste_dedos_meca500
```

O script `montar_meca500_j2` permite testar somente a montagem até a J2. Ele pode ser executado separadamente a partir do modelo inicial.

Abra o modelo da etapa desejada e clique em **Run**. No Multibody Explorer, use o botão de reprodução na barra inferior. O ensaio dos dedos mantém a caixa de 50 g fixa para verificar a abertura e o encaixe. O transporte da caixa com contato físico ainda precisa ser implementado. A versão mais recente do script dos dedos ajusta a configuração da junta prismática e ainda precisa de teste no MATLAB Online.

## Arquivos de referência

- [Guia das seis juntas](docs/Meca500_6GL_guia.md)
- [Propriedades inerciais estimadas pelo CAD](docs/meca500_inercia_estimada.csv)
- [ZIPs originais do fabricante](cad-originais)
- [Página oficial de CAD do Meca500 e da MEGP 25LS](https://resources.mecademic.com/en/files/meca500.html)
