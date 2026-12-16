# Meca500 (antropomórfico 6 GDL): cinemática, dinâmica por Euler-Lagrange e controle no Simulink

O projeto implementa a cadeia que o professor mostrou no quadro, com o Meca500 e o modelo 3D do CAD:

**Planejar a tarefa → Cinemática inversa (q_d, q̇_d, q̈_d) → Controlador (torque computado / dinâmica inversa) → Planta (dinâmica direta por Euler-Lagrange) → ∫ → ∫ → q → modelo 3D**

Há scopes em todos os sinais, inclusive nos erros e, ė e ë.

## Arquivos

| Arquivo | Função |
|---|---|
| `meca500_projeto.m` | Gera o modelo 3D do braço no Simscape Multibody a partir do CAD (STEP embutido no arquivo) |
| `ferramenta_vacuo_meca500.step` | CAD da ventosa (TCP a 80 mm da flange) |
| `controle_EL/meca500_parametros.m` | Parâmetros **constantes**: D-H medido no CAD, massas, CM e inércias dos elos, ganhos, tarefa |
| `controle_EL/meca500_cd.m`, `meca500_dh_A.m` | Cinemática direta (D-H) |
| `controle_EL/meca500_ci.m` | Cinemática inversa analítica (`A cosθ + B senθ = C` + punho esférico) |
| `controle_EL/meca500_jacobiano.m` | Jacobiano geométrico J e sua derivada J̇ |
| `controle_EL/meca500_dls.m` | Mínimos quadrados amortecidos (DLS) perto de singularidades (usado por `meca500_singularidade_dls`) |
| `controle_EL/meca500_singularidade_dls.m` | Trajetória que passa perto da singularidade do punho: inversa exata x DLS (botão "Singularidade (DLS)") |
| `controle_EL/meca500_dinamica.m` | Euler-Lagrange pelos Jacobianos dos centros de massa (como no quadro): M, H1 (centrífugo), H2 (Coriolis), D (atrito), G |
| `controle_EL/meca500_dinamica_pseudoinercia.m` | Mesmos termos pela pseudoinércia do livro (Cap. 4), só para conferência no `meca500_testes` |
| `controle_EL/meca500_tarefa.m`, `meca500_tarefa_padrao.m` | Trajetórias em plano inclinado (volta ou reta), elipsoide e superfície qualquer; ferramenta com tangente, normal e produto vetorial |
| `controle_EL/meca500_ganhos.m` | Ganhos automáticos Kp e Kd (critério 2%/5% e tempo de acomodação) |
| `controle_EL/meca500_workspace_janela.m` | Janela interativa do espaço de trabalho (casca 3D e corte/projeção por plano XY, XZ ou YZ), no estilo do app de cinemática |
| `controle_EL/meca500_cena_stl.m` | Gera a superfície de teste e o caminho desejado (STL em `controle_EL/cena`) que aparecem no 3D do Simulink |
| `controle_EL/meca500_eixos_stl.m` | Setas e letras X, Y, Z dos referenciais {0} e {T} no 3D (cor: x vermelho, y verde, z azul). Os referenciais {1} a {6} da D-H (presos aos elos) sao opcionais: caixa na interface, so barras coloridas |
| `controle_EL/meca500_workspace.m` | Espaço de trabalho (corte radial, vista de cima, 3D com a mesa e margem de cada junta aos limites) com a trajetória sobreposta |
| `controle_EL/meca500_carga.m` | Peso e inércia da bolinha vistos pelo robô (tarefa 4) |
| `controle_EL/meca500_escolher_pontos.m`, `meca500_escolher_pontos_registrar.m`, `meca500_validar_reta.m` | Tarefa 5: escolha do ponto 1 e do ponto 2 da reta com o mouse e conferência da reta inteira |
| `controle_EL/meca500_tela.m`, `meca500_figura.m` | Tamanho das janelas e figuras de acordo com o monitor |
| `controle_EL/meca500_arquivos_cad.m` | Confere os arquivos STEP do CAD e corrige os caminhos dentro do `.slx` |
| `controle_EL/meca500_montar_simulink.m` | Monta `Meca500_EL_controle.slx` com toda a cadeia e o modelo 3D. O código de cinemática e dinâmica é **copiado para dentro** dos blocos MATLAB Function, então o `.slx` roda sozinho; de fora vem só a struct `P` de constantes |
| `controle_EL/meca500_preparar_apresentacao.m` | Antes de apresentar: monta, salva como modelo pronto e simula uma vez cada tarefa (1 a 5), para que na hora a simulação comece em poucos segundos |
| `controle_EL/meca500_ver_graficos.m` | Janela única para ver os gráficos salvos, um por vez |
| `controle_EL/meca500_graficos.m` | Gráficos do relatório (desejado × obtido, erros, torques, termos da dinâmica) |
| `controle_EL/meca500_simular_sem_simulink.m` | Mesma cadeia em MATLAB puro (RK4), para conferir o Simulink |
| `controle_EL/meca500_testes.m` | Verificações numéricas (CI, J, J̇, energia, Christoffel, Jacobianos do quadro × pseudoinércia do livro, DLS, polinômios de 3ª/5ª/7ª ordem) |

## Jeito mais fácil: a central (`app_meca500`)

Abra `app_meca500.m`, na raiz do repositório, e clique em **Run** (ou digite `app_meca500` na Command Window). A janela tem tudo em botões:

1. **Escolha a movimentação:** plano inclinado, elipsoide, superfície qualquer, levar a bolinha do berço A ao B ou reta no plano inclinado. Ali também ficam os ganhos: tempo de acomodação, critério de 2% ou 5%, ζ, incerteza do modelo e a lei temporal s(τ) (polinômio de 3ª, 5ª ou 7ª ordem; a 5ª é o padrão). Kp e Kd aparecem na hora.
2. **Execute na ordem:**
   1. **Ver espaço de trabalho**
   2. **Montar o Simulink**
   3. **Simular**, que move o braço no 3D
   4. **Gerar os gráficos**: salva os PNG em `controle_EL/figuras/tarefaK/` sem abrir dezenas de janelas e mostra todos numa janela só, um por vez (lista à esquerda, botões Anterior/Próximo).

   **FAZER TUDO** executa 2 → 3 → 4 de uma vez e só salva os gráficos; para vê-los, clique em **Ver gráficos**. Se você mudar a escolha, a central monta o Simulink de novo sozinha antes de simular.
3. **Modelo pronto (sem montar de novo):**
   - Depois de uma simulação que deu certo, clique em **Salvar como modelo pronto**. Isso grava `controle_EL/Meca500_pronto_tarefaK.slx` e um `.mat` com os ganhos usados.
   - Da próxima vez, use **Abrir modelo pronto**. O modelo abre direto, sem gerar os blocos de novo. **Simular** também usa o modelo pronto, se ele existir para a mesma tarefa e os mesmos ganhos.
   - Para guardar no GitHub, envie os dois arquivos (`.slx` e `.mat`).
4. **Botões extras:**
   - Abrir diagrama montado
   - **Diagnosticar**: mostra as versões dos toolboxes, confere os arquivos STEP do CAD e lista os modelos prontos. Se o CAD estiver faltando ou corrompido, a central oferece gerar de novo (`meca500_projeto`).
   - **Ver gráficos**: abre a janela única com os gráficos já salvos da tarefa escolhida (inclui o espaço de trabalho)
   - Verificar cálculos (`meca500_testes`)
   - Conferir sem Simulink (a mesma cadeia em MATLAB puro)
   - **Pontos da reta (5)**: na tarefa 5, escolhe o ponto 1 e o ponto 2 da reta com o mouse, dentro da região alcançável
   - **Singularidade (DLS)**: a ferramenta gira com a ponta parada e passa perto de q5 = 0; compara a inversa exata com o DLS e salva `figuras/singularidade_dls.png`

A caixa de baixo mostra o que está acontecendo. Se der erro, a mensagem aparece numa janela para copiar. O tamanho da central se ajusta à resolução do monitor.

## Roda em qualquer PC

- **Sistema:** Windows, macOS, Linux ou MATLAB Online. Todos os caminhos são montados com `fullfile`, e os arquivos `.m` só têm caracteres ASCII, então não há problema de acentuação entre sistemas.
- **Tela:** a central e todas as figuras leem o tamanho do monitor (`meca500_tela`, `meca500_figura`). Em notebooks pequenos elas encolhem e ficam centralizadas; em telas grandes crescem um pouco. A fonte e as alturas dos botões acompanham o tamanho. Os PNG salvos têm sempre o mesmo tamanho, qualquer que seja a tela.
- **Pasta:** o modelo do Simulink (inclusive o modelo pronto) corrige sozinho, ao abrir e ao rodar, os caminhos dos arquivos STEP do CAD para a pasta onde o projeto estiver.
- **Versão:** MATLAB R2018b ou mais novo, com Simulink, Simscape e Simscape Multibody.

## Baixar com a pasta chamada `Antropomorfico_3D`

O botão **Code → Download ZIP** do GitHub sempre põe `-main` no fim do nome da pasta (`Antropomorfico_3D-main`); isso é do GitHub e não dá para mudar pelo repositório. Para a pasta vir só como `Antropomorfico_3D`, use um destes jeitos:

1. **Direto no MATLAB Online (mais fácil):** abra o link abaixo. Ele copia o repositório para o MATLAB Drive na pasta `Antropomorfico_3D`.
   https://matlab.mathworks.com/open/github/v1?repo=BlackLotus127/Antropomorfico_3D
2. **Pela Command Window** (MATLAB R2023b ou mais novo), na pasta onde quer o projeto:
   ```matlab
   gitclone("https://github.com/BlackLotus127/Antropomorfico_3D.git");
   cd Antropomorfico_3D
   app_meca500
   ```
3. **Download ZIP:** depois de descompactar, renomeie `Antropomorfico_3D-main` para `Antropomorfico_3D`.

O nome da pasta não importa para o código: os caminhos são montados a partir de onde os arquivos estão. Então qualquer um dos três jeitos funciona igual.

## Como rodar no MATLAB Online

Requisitos: Simulink, Simscape e Simscape Multibody.

1. Prefira trazer o projeto direto do GitHub, em vez de enviar arquivo por arquivo para o Drive. Pode ser pelo link de abrir no MATLAB Online ou pela Command Window:
   ```matlab
   cd('/MATLAB Drive'); gitclone('https://github.com/BlackLotus127/Antropomorfico_3D.git', 'Antropomorfico_3D')
   ```
   Para atualizar, use uma pasta **nova** e apague a antiga pelo site do MATLAB Drive. Não sobrescreva arquivos com o MATLAB aberto usando a pasta, porque o MATLAB pode ficar com a versão antiga na memória e dar "Can't open file".
2. Na Command Window, a partir da pasta `controle_EL`:

```matlab
meca500_testes                     % confere as contas (deve imprimir erros ~1e-10)
meca500_workspace(1)               % espaço de trabalho ANTES da trajetória
meca500_montar_simulink(1)         % 1 = plano inclinado, 2 = elipsoide, 3 = superfície qualquer, 4 = ciclo A -> B, 5 = reta no plano
out = sim('Meca500_EL_controle');  % ou o botão Run do Simulink
meca500_graficos(out)              % figuras em controle_EL/figuras (abre as janelas)
```

Os arquivos temporários que o Simulink gera a cada simulação (`slprj/`, `*.slxc`) vão para uma pasta temporária do sistema, fora do projeto (`meca500_ambiente`, chamado pela central e por `meca500_montar_simulink`). Assim eles não entram na sincronização do MATLAB Drive, que deixava o navegador de pastas lento ou com "unexpected error". As peças do 3D (`controle_EL/cena/*.stl`) só são regravadas quando mudam.

Na primeira execução, `meca500_montar_simulink` chama `meca500_projeto(0)` para extrair o CAD e gerar o modelo 3D. Isso cria a pasta `Meca500_braco_limpo/`.

### Blocos do Simulink (`Meca500_EL_controle.slx`)

| Bloco | O que faz |
|---|---|
| Planejar a Tarefa | Pose desejada `0T_T(t)`, V, W, A, α na superfície |
| **Cinemática Inversa q_d** | `0T_T → q_d` (analítica) |
| Velocidades / Acelerações | `dq_d = J⁻¹[V;W]`, `ddq_d = J⁻¹([A;α] − J̇ dq_d)` |
| **Controlador (dinâmica inversa)** | `τc = M[ddq_d + Kd ė + Kp e] + H1 + H2 + D + G − Qext` |
| **Planta (dinâmica direta)** | `ddq = M⁻¹(τc − H1 − H2 − D − G + Qext)` → integradores → modelo 3D |
| **Cinemática Direta (q → 0T_T)** | Pose obtida da ponta a partir do `q` integrado; erros de posição e orientação |
| Torque calculado em q_d | Dinâmica inversa na trajetória desejada (comparação com τc) |
| Carga externa (bolinha) | Tarefa 4: com a bolinha na ventosa, `F = m(g − a)`, `M = r z_T × F` → `Qext = Jᵀ[F; M]` |

O modelo 3D inclui a mesa (tampo 500×400×20 mm e quatro pernas), para o braço não ficar solto no espaço. Na tarefa 4 entram também os berços A e B e a bolinha (raio de 25 mm), com as medidas da primeira versão do projeto.

### Tarefa extra: levar a bolinha do berço A ao berço B (`meca500_montar_simulink(4)`)

Agora a bolinha não é mais levada por ângulos de junta prontos. O ciclo é planejado no espaço cartesiano e passa pela mesma cadeia das superfícies: cinemática inversa, controle por dinâmica inversa, dinâmica direta (Euler-Lagrange) e integradores.

1. Repouso → acima de A → desce na vertical até o topo da esfera → pega → sobe.
2. Transporte em arco (sobe mais 40 mm no meio do trecho) → desce em B → solta → sobe → volta ao repouso.
3. Cada trecho usa o perfil de 5ª ordem e para em cada ponto de passagem, então velocidade e aceleração são contínuas.
4. Ferramenta: `x_T` vertical para baixo (a ventosa ataca o topo da esfera, x furando), `y_T` radial (acompanha o giro da base) e `z_T = x_T × y_T`.
5. Enquanto está presa, a bolinha (30 g) entra na dinâmica como esforço externo na ponta. O controlador também compensa essa carga.

Os pontos e tempos ficam em `meca500_tarefa_padrao.m` (`S.ciclo`).

Para mudar os ganhos (tempo de acomodação, 2% ou 5%, ζ), a incerteza do modelo ou a força externa, edite os campos `P.ctrl.*`, `P.Fext` e `P.Mext` em `meca500_parametros.m` e rode `meca500_montar_simulink` de novo.

As antigas funções de cálculo (`meca500_projeto('calculos', q, dq, ddq)`) continuam no arquivo e conferem com a nova dinâmica.
