> **Rascunho** — versão final do relatório será feita depois da validação no MATLAB.

# Robô antropomórfico Meca500 (6 GDL): cinemática, dinâmica por Euler-Lagrange e controle no Simulink

Este texto acompanha o código da pasta `controle_EL/`. Cada equação indica a função em que foi implementada, para que o código possa ser auditado (plano v2, seção 5).

---

## 1. Arquitetura (quadro de 04/11)

```
 t ─► Planejar a Tarefa ─ 0T_T ─► Cinemática Inversa ─ q_d ─────────────────────┐
        (meca500_tarefa)  V, Ω ─►  q̇_d = J⁻¹[V; Ω] ─ q̇_d ─────────────────────┤
                          A, α ─►  q̈_d = J⁻¹([A; α] − J̇ q̇_d) ─ q̈_d ────────────┤
                                                                               ▼
                         ┌──────── Controlador (DINÂMICA INVERSA) ────────────────┐
                         │ τc = M[q̈_d + Kd(q̇_d − q̇) + Kp(q_d − q)] + H1+H2+D+G − Qext │
                         └──────────────────────────┬─────────────────────────────┘
                                                    ▼ τc
                         ┌──────── Planta (DINÂMICA DIRETA) ──────────────────────┐
                         │ q̈ = M⁻¹(τc − H1 − H2 − D − G + Qext)                   │
                         └──────────────────────────┬─────────────────────────────┘
                                             q̈ ─► ∫ ─ q̇ ─► ∫ ─ q ─► modelo 3D (CAD)
                                                     └──────┴──── realimentação
 Scopes: x, q_d, q̇_d, q̈_d, τc, q̈, q̇, q, H1, H2, D, G, e, ė, ë
```

Toda a cadeia roda dentro de `Meca500_EL_controle.slx`, montado por `meca500_montar_simulink.m`. O único dado vindo de fora é a estrutura constante `P` (`meca500_parametros.m`): geometria D-H tirada do CAD, massas, pseudoinércias, ganhos e descrição da tarefa. Nenhuma junta recebe trajetória pronta. O CAD apenas mostra o `q` que sai do segundo integrador.

---

## 2. Cinemática direta (Denavit-Hartenberg) — `meca500_dh_A.m`, `meca500_cd.m`

Convenção D-H padrão (Niku, Cap. 2):

$$A_i = \mathrm{Rot}(z,\theta_i)\,\mathrm{Trans}(0,0,d_i)\,\mathrm{Trans}(a_i,0,0)\,\mathrm{Rot}(x,\alpha_i)=
\begin{bmatrix} c\theta_i & -s\theta_i c\alpha_i & s\theta_i s\alpha_i & a_i c\theta_i\\ s\theta_i & c\theta_i c\alpha_i & -c\theta_i s\alpha_i & a_i s\theta_i\\ 0 & s\alpha_i & c\alpha_i & d_i\\ 0&0&0&1\end{bmatrix}$$

Parâmetros medidos no STEP da Mecademic, que é o mesmo CAD do modelo Simscape:

| i | θᵢ | dᵢ [mm] | aᵢ [mm] | αᵢ |
|---|----|--------|--------|----|
| 1 | q₁ | 49,378 | 0 | −90° |
| 2 | q₂ − 90° | 0 | 135 | 0 |
| 3 | q₃ | 0 | 38 | −90° |
| 4 | q₄ | 120 | 0 | +90° |
| 5 | q₅ | 0 | 0 | −90° |
| 6 | q₆ | 70 | 0 | 0 |

$$ {}^0T_6 = A_1A_2A_3A_4A_5A_6,\qquad {}^0T_T = {}^0T_6\,{}^6T_T,\qquad {}^6T_T=\mathrm{Rot}(z,90°)\,\mathrm{Trans}(0,0,80\text{ mm})$$

${}^6T_T$ é a ventosa (`ferramenta_vacuo_meca500.step`, ponta a 80 mm da face da flange). A base {0} fica no eixo de J1 e se relaciona com o mundo do CAD por ${}^WT_0 = \mathrm{Trans}(-15{,}543\text{ mm},0,0)\,\mathrm{Rot}(z,-90°)$.

**Validação:** em 200 configurações aleatórias, ${}^WT_0\,{}^0T_6$ coincide com a cadeia de transformações do Simscape (`meca500_projeto.m`), com erro < 1×10⁻⁵ m.

---

## 3. Espaço de trabalho (antes da trajetória) — `meca500_workspace.m`

O espaço de trabalho vem só da geometria e dos limites articulares, calculado **antes** de se escolher a trajetória. Sorteiam-se 60.000 configurações dentro de $[q_{min}, q_{max}]$ e aplica-se a cinemática direta. O corte radial $(r, z)$ recebe uma fronteira contínua (`boundary`) e uma legenda.

Depois se sobrepõe a superfície com a trajetória, colorida pela **margem** (em graus) até o limite articular mais próximo. As posições padrão das três superfícies foram escolhidas com essa ferramenta: margem mínima de cerca de 20°.

---

## 4. Cinemática inversa analítica — `meca500_ci.m`

O Meca500 tem punho esférico (os eixos de J4, J5 e J6 se cruzam), por isso a posição e a orientação se desacoplam.

**Centro do punho:** ${}^0T_6 = {}^0T_T\,({}^6T_T)^{-1}$, $\;p_c = p_6 - d_6\,z_6$.

**Junta 1:** $q_1 = \operatorname{atan2}(p_{cy}, p_{cx})$ (ou $+\pi$, ombro para trás).

**Juntas 2 e 3.** No plano do braço, com $r = c_1 p_{cx} + s_1 p_{cy}$ e $s = p_{cz} - d_1$:

$$r = a_2 s_2 + d_4 c_{23} + a_3 s_{23},\qquad s = a_2 c_2 - d_4 s_{23} + a_3 c_{23}$$

Somando os quadrados e usando $s_2c_{23}-c_2s_{23}=-s_3$ e $s_2s_{23}+c_2c_{23}=c_3$:

$$\underbrace{2a_2a_3}_{A}\cos q_3 + \underbrace{(-2a_2d_4)}_{B}\sin q_3 = \underbrace{r^2+s^2-a_2^2-a_3^2-d_4^2}_{C}$$

$$q_3 = \operatorname{atan2}(B,A) \pm \arccos\!\left(\frac{C}{\sqrt{A^2+B^2}}\right)$$

O sinal escolhe o cotovelo (cima ou baixo). Se $|C| > \sqrt{A^2+B^2}$, a pose está fora do alcance.

Expandindo $c_{23}, s_{23}$ com $k_1 = a_2 - d_4 s_3 + a_3 c_3$ e $k_2 = d_4 c_3 + a_3 s_3$: $r = k_1 s_2 + k_2 c_2$ e $s = k_1 c_2 - k_2 s_2$, logo

$$q_2 = \operatorname{atan2}(k_1 r - k_2 s,\; k_2 r + k_1 s)$$

**Punho.** ${}^3R_6 = ({}^0R_3)^T\,{}^0R_6 = R_z(q_4)R_x(90°)R_z(q_5)R_x(-90°)R_z(q_6)$, cujos elementos são

$$r_{13}=-c_4s_5,\; r_{23}=-s_4s_5,\; r_{33}=c_5,\; r_{31}=s_5c_6,\; r_{32}=-s_5s_6$$

$$q_5 = \operatorname{atan2}\!\left(\pm\sqrt{r_{13}^2+r_{23}^2},\, r_{33}\right),\quad q_4=\operatorname{atan2}(-r_{23}/s_5,\,-r_{13}/s_5),\quad q_6=\operatorname{atan2}(-r_{32}/s_5,\, r_{31}/s_5)$$

Se $s_5 \approx 0$ (singularidade do punho), só $q_4+q_6=\operatorname{atan2}(r_{21},r_{11})$ é definido, e mantém-se o $q_4$ anterior. Para garantir continuidade, $q_1$, $q_4$ e $q_6$ são levados ao representante $q+2k\pi$ mais próximo da solução anterior.

**Validação:** em 300 poses aleatórias, CD → CI → CD reconstrói a pose com erro de 3×10⁻¹⁵.

---

## 5. Cinemática diferencial — `meca500_jacobiano.m`

Jacobiano geométrico da ponta (juntas rotativas):

$$J_{L,i} = z_{i-1}\times(p - o_{i-1}),\qquad J_{A,i}=z_{i-1},\qquad \begin{bmatrix}V\\ \Omega\end{bmatrix}=J\,\dot q$$

Derivando no tempo, com $\omega_{i-1}=\sum_{k<i} z_{k-1}\dot q_k$ e $\dot z_{i-1} = \omega_{i-1}\times z_{i-1}$:

$$\dot J_{L,i} = \dot z_{i-1}\times(p-o_{i-1}) + z_{i-1}\times(\dot p - \dot o_{i-1}),\qquad \dot J_{A,i} = \dot z_{i-1}$$

$$\boxed{\dot q_d = J^{-1}\begin{bmatrix}V\\ \Omega\end{bmatrix}}\qquad \boxed{\ddot q_d = J^{-1}\left(\begin{bmatrix}A\\ \alpha\end{bmatrix} - \dot J\,\dot q_d\right)}$$

**Validação:** J e J̇ conferem com diferenças finitas da cinemática direta (erro de 3×10⁻¹¹).

---

## 6. Planejamento e referencial da ferramenta — `meca500_tarefa.m`, `meca500_tarefa_padrao.m`

**Percurso × trajetória (Cap. 5).** A geometria depende só de $s\in[0,1]$. O tempo entra por um polinômio de 5ª ordem, que tem posição, velocidade e aceleração nulas nas pontas:

$$s(\tau)=10\tau^3-15\tau^4+6\tau^5,\quad \tau=\frac{t-t_0}{T}$$

$$V = p'(s)\dot s,\quad A = p''(s)\dot s^2 + p'(s)\ddot s,\quad \Omega = w(s)\dot s,\quad \alpha = w'(s)\dot s^2 + w(s)\ddot s,\quad [w]_\times = R'(s)R(s)^T$$

**Superfícies obrigatórias** (em {0}). Em cada uma, a ponta percorre uma volta fechada de 6 s:

1. **Plano inclinado:** normal $n = R_y(-20°)R_x(10°)\,\hat z$, volta de raio 40 mm.
2. **Elipsoide:** semieixos (80, 60, 50) mm, volta na latitude de 25° a partir do polo; $n \propto \left(\frac{x-x_c}{a^2},\frac{y-y_c}{b^2},\frac{z-z_c}{c^2}\right)$.
3. **Superfície qualquer:** $z = z_0 + A\sin(k(x-x_c))\cos(k(y-y_c))$, com $A=10$ mm e $k = 2\pi/120$ mm; $n \propto (-f_x,-f_y,1)$.

**Referencial da ferramenta (correção prioritária do professor).** Para a ferramenta não atacar a superfície de lado, ${}^0R_T$ é formada por três vetores ortogonais:

$$z_T = -n \;(\text{normal à superfície, apontando para ela}),\qquad x_T = \frac{t - (t\cdot z_T)z_T}{\|\cdot\|}\;(\text{tangente à trajetória}),\qquad y_T = z_T\times x_T\;(\text{produto vetorial})$$

**Validação:** $V$ e $\Omega$ do bloco conferem com a derivada numérica de ${}^0T_T(t)$ (erros de 10⁻⁸ e 10⁻⁶).

---

## 7. Dinâmica por Euler-Lagrange — `meca500_dinamica.m`

### 7.1 Lagrangiano

$$L = E_c - E_p,\qquad \tau_i + Q_{ext,i} = \frac{d}{dt}\frac{\partial L}{\partial \dot q_i} - \frac{\partial L}{\partial q_i} + \frac{\partial E_d}{\partial \dot q_i}$$

com a função de dissipação $E_d = \tfrac12\sum_i B_i\dot q_i^2$ (atrito viscoso), conforme o quadro de 09/11.

### 7.2 Matriz de pseudoinércia (Cap. 4)

Para o elo $p$, com $\bar r = [x\;y\;z\;1]^T$ no referencial do elo:

$$J_p = \int \bar r\,\bar r^T dm = \begin{bmatrix} \frac{-I_{xx}+I_{yy}+I_{zz}}{2} & I_{xy} & I_{xz} & m\bar x\\ I_{xy} & \frac{I_{xx}-I_{yy}+I_{zz}}{2} & I_{yz} & m\bar y\\ I_{xz} & I_{yz} & \frac{I_{xx}+I_{yy}-I_{zz}}{2} & m\bar z\\ m\bar x & m\bar y & m\bar z & m\end{bmatrix}$$

Na implementação, os segundos momentos são obtidos do tensor no CM ($S_{cm}=\tfrac12\mathrm{tr}(I_{cm})E-I_{cm}$) e transladados para a origem do elo ($S_O = S_{cm}+m\,\bar c\bar c^T$). Massas, CMs e tensores vêm do CAD, foram transformados para os referenciais D-H e são avaliados **uma única vez** em `meca500_parametros.m`. A ventosa (91 g) é somada ao elo 6 pelo teorema dos eixos paralelos.

### 7.3 Derivadas das transformações

$$U_{pj} = \frac{\partial\,{}^0T_p}{\partial q_j} = A_1\cdots A_{j-1}\,Q\,A_j\cdots A_p = \Delta_j\,{}^0T_p,\qquad \Delta_j = {}^0T_{j-1}\,Q\,({}^0T_{j-1})^{-1},\quad Q=\begin{bmatrix}0&-1&0&0\\1&0&0&0\\0&0&0&0\\0&0&0&0\end{bmatrix}$$

$$U_{pjk} = \frac{\partial U_{pj}}{\partial q_k} = \Delta_{\min(j,k)}\,\Delta_{\max(j,k)}\,{}^0T_p\quad (j,k\le p)$$

### 7.4 Energias

$$E_c = \tfrac12\sum_{p=1}^{6}\sum_{j=1}^{p}\sum_{k=1}^{p}\mathrm{Tr}\!\left(U_{pj}J_pU_{pk}^T\right)\dot q_j\dot q_k + \tfrac12\sum_i I_{i(act)}\dot q_i^2,\qquad E_p = \sum_{p=1}^{6} -m_p\,g^T\,{}^0T_p\,\bar r_p$$

com $g = [0\;0\;-9{,}80665\;0]^T$.

**Inércia dos atuadores.** $I_{i(act)} = n_i^2 J_{m,i}$ é a inércia do rotor do motor (mais o gerador de onda do redutor), $J_{m,i}$, vista do lado da junta através da redução $n_i$. A Mecademic não publica esses dados do Meca500, então foram usadas **estimativas**: $J_m = 4\times10^{-7}$ kg·m² nas juntas 1–3, $1\times10^{-7}$ kg·m² no punho (4–6) e $n = 100$ em todas, o que dá $I_{act} = [4\;4\;4\;1\;1\;1]\times10^{-3}$ kg·m² (`P.Jmotor`, `P.reducao` em `meca500_parametros.m`). Esse termo entra só na diagonal de $M$ e não depende da pose. Nas juntas do punho, cujos elos são leves, ele domina a inércia vista pelo controlador, o que é típico de robôs com redutor.

### 7.5 Equação de movimento e termos separados

$$\tau_i + Q_{ext,i} = \underbrace{\sum_j D_{ij}\ddot q_j + I_{i(act)}\ddot q_i}_{\text{inercial } (M\ddot q)} + \underbrace{\sum_j D_{ijj}\dot q_j^2}_{H_1:\ \text{centrífugo}} + \underbrace{\sum_{j\ne k} D_{ijk}\dot q_j\dot q_k}_{H_2:\ \text{Coriolis}} + \underbrace{B_i\dot q_i}_{D:\ \text{atrito}} + \underbrace{D_i}_{G:\ \text{gravitacional}}$$

$$D_{ij}=\sum_{p=\max(i,j)}^{6}\mathrm{Tr}(U_{pj}J_pU_{pi}^T),\qquad D_{ijk}=\sum_{p=\max(i,j,k)}^{6}\mathrm{Tr}(U_{pjk}J_pU_{pi}^T),\qquad D_i=\sum_{p=i}^{6}\left(-m_p\,g^TU_{pi}\bar r_p\right)$$

$$Q_{ext} = J_L^T F + J_A^T M \qquad(\text{esforço na ponta da ferramenta, quadro de 09/11})$$

Na forma matricial do quadro: $\;M\ddot q + H_1 + H_2 + D + G = \tau + Q_{ext}$.

- **Dinâmica inversa** (controlador e torque calculado): dado $(q,\dot q,\ddot q)$, obter $\tau$.
- **Dinâmica direta** (planta): $\ddot q = M^{-1}(\tau - H_1 - H_2 - D - G + Q_{ext})$, integrada duas vezes.

### 7.6 Validação da dinâmica (`meca500_testes.m`)

| Verificação | Resultado |
|---|---|
| $M$ e $G$ pela pseudoinércia × formulação do quadro ($E_c=\frac12 m v_{cm}^Tv_{cm}+\frac12\omega^T\,{}^0I\,\omega$, $E_p=-m g^Tp_{cm}$) | diferença de 10⁻¹⁸ |
| $H_1+H_2$ × símbolos de Christoffel de $M(q)$ | 4×10⁻¹² |
| Movimento livre sem atrito: conservação de $E_c+E_p$ (0,5 s, RK4) | variação de 3×10⁻¹¹ J (com E = 4,13 J) |
| $M$ simétrica e definida positiva | sim |
| $M$, $G$, $H$ × método antigo do CAD (`meca500_projeto('calculos')`) | iguais até o arredondamento dos dados do CAD |

---

## 8. Controle por torque computado — controlador no Simulink, `meca500_ganhos.m`

$$\tau_c = M\left[\ddot q_d + K_d(\dot q_d-\dot q) + K_p(q_d-q)\right] + H_1 + H_2 + D + G - Q_{ext}$$

Substituindo na planta (modelo perfeito): $M[\ddot e + K_d\dot e + K_p e]=0$. Como $M\neq 0$:

$$\ddot e + K_d\dot e + K_p e = 0 \;\equiv\; \ddot x + 2\zeta\omega_n\dot x + \omega_n^2x = 0\;\Rightarrow\; K_p=\omega_n^2,\quad K_d = 2\zeta\omega_n$$

**Ganhos automáticos.** Dados o tempo de acomodação $t_s$, o critério (2% ou 5%) e $\zeta$, resolve-se numericamente, na resposta livre exata normalizada, o tempo adimensional $x=\omega_n t_s$ a partir do qual $|e(t)|/e_0$ fica abaixo do critério. Depois, $\omega_n = x/t_s$. Para $\zeta=1$: $x=5{,}83$ (2%) e $x=4{,}74$ (5%). Padrão: $t_s=0{,}5$ s, 2%, $\zeta=1$ → $\omega_n=11{,}7$ rad/s, $K_p=136$, $K_d=23{,}3$. Basta mudar `P.ctrl.ts`, `P.ctrl.criterio` e `P.ctrl.zeta`.

`P.ctrl.incerteza` faz o controlador usar massas e inércias diferentes das da planta, para estudar a robustez (com 0, o modelo é perfeito).

---

## 9. Resultados

As simulações rodam com `meca500_simular_sem_simulink.m` (mesma cadeia, RK4) e no Simulink. A condição inicial tem erro proposital de (2°, −2°, 2°, 0, 0, 0) para mostrar a convergência. As figuras ficam em `controle_EL/figuras/`, geradas por `meca500_graficos`.

*(Rascunho: esta seção será completada com os gráficos do Simulink quando os códigos estiverem validados no MATLAB.)*

Resultado preliminar (plano inclinado, simulação sem Simulink): o erro inicial de 2° converge para 3×10⁻⁸ rad antes de 1,5 s; depois disso, o erro da ponta fica em 3×10⁻⁹ m e |τc − τ calculado| < 3×10⁻⁸ N.m. O termo gravitacional domina em J2 e J3 (~0,8 N.m RMS). Os termos centrífugo e de Coriolis ficam abaixo de 3×10⁻³ N.m, uma ou duas ordens de grandeza menores, como esperado em baixas velocidades.

---

## 10. Como executar (MATLAB Online)

```matlab
cd controle_EL
meca500_testes              % verificações numéricas (seção 7.6)
meca500_workspace(1)        % 1) espaço de trabalho ANTES da trajetória
meca500_montar_simulink(1)  % 2) monta Meca500_EL_controle.slx (1 plano, 2 elipsoide, 3 superfície qualquer)
out = sim('Meca500_EL_controle');   % ou botão Run
meca500_graficos(out)       % 3) gráficos do relatório
```

---

## 11. Checklist do plano v2 (antropomórfico)

| Exigência | Onde |
|---|---|
| Cinemática direta e inversa | §2, §4 — `meca500_cd`, `meca500_ci` |
| Dinâmica por Euler-Lagrange, deduzida, com pseudoinércia $J_i$, $U_{ij}$, $D_{ij}$, $D_{ijk}$, $D_i$ | §7 — `meca500_dinamica` |
| Dinâmica dentro do Simulink, sem acionamento forçado nas juntas | §1 — blocos Controlador/Planta + 2 integradores |
| Cadeia Planejamento → CI → Controlador → Dinâmica → Integrador, com scopes das juntas | `meca500_montar_simulink` |
| Modelo 3D com CAD | modelo Simscape gerado por `meca500_projeto` + ventosa |
| Exportar da interface apenas parâmetros constantes | `meca500_parametros` (estrutura `P`) |
| Espaço de trabalho antes da trajetória, fronteira limpa e legenda | §3 — `meca500_workspace` |
| Referencial da ferramenta: tangente, normal e produto vetorial | §6 — `meca500_tarefa` |
| Trajetórias em plano inclinado, elipsoide e superfície qualquer | §6 — `meca500_tarefa_padrao(1..3)` |
| Desejado × obtido (posição, velocidade, aceleração) e curvas de erro | figuras 01–06 |
| Torque de controle e ganhos automáticos (2%/5%, $t_s$) | §8, figura 07 — `meca500_ganhos` |
| Torque de saída × torque calculado; termos inercial, centrífugo, Coriolis e gravitacional separados | figuras 07–09 |
