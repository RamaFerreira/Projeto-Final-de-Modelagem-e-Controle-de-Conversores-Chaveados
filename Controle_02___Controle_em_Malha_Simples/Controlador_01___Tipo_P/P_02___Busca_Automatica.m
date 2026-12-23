% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : P_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA do melhor Controlador P em Malha Simples
%              sobre -Gvpvd(s) no PIOR CASO CCM da Malha Externa, varrendo
%              K_dB (igual ao loop da Aula 07) e escolhendo o menor erro
%              estacionário que respeita as margens de estabilidade.
%              Gera APENAS 2 figuras:
%                Fig. 1 -> Diagrama de Bode da FTMA compensada (Melhor P)
%                Fig. 2 -> Resposta ao Degrau Unitário (0 -> 1) (Melhor P)
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
% --- 1.1 FAIXA DE BUSCA DO GANHO PROPORCIONAL K_dB (Gc = 10^(K_dB/20)) ---
K_dB_min  = -100.0;      % Menor ganho testado [dB]
K_dB_max  =  100.0;      % Maior ganho testado [dB] (instabiliza em -42,81 dB)
passo_dB  =  0.1;        % Passo da varredura [dB]

% --- 1.2 CRITÉRIOS DE PROJETO (MARGENS MÍNIMAS DESEJADAS) ---
GM_min_dB  = 6.0;       % Margem de Ganho mínima obrigatória [dB] (padrão >= 6 dB)
PM_min_deg = 60.0;      % Margem de Fase desejada [graus] (padrão >= 60°)

% --- 1.3 PARÂMETROS DA PLANTA NO PIOR CASO CCM DA MALHA EXTERNA (Gvpvd) ---
L12    = 612e-6;        % Indutor L1 = L2 (-10%) [H]
L3     = 4.23e-3;       % Indutor L3 (-10%) [H]
C1     = 4.23e-6;       % Capacitor C1 (-10%) [F]
CPV    = 517e-6;        % Capacitor de entrada C_PV (+10%) [F]
r_pv   = 6.320;         % Resistência dinâmica FV (mín. irradiância) [Ohm]
D1     = 0.9000;        % Razão cíclica máxima MPPT (Vpv = 22,1 V, RHPZ) [-]
Vo     = 400.0;         % Barramento CC regulado pelo inversor [V]
R_load = 0.10;          % Resistência de desacoplamento do barramento [Ohm]
fs     = 50e3;          % Frequência de chaveamento [Hz]

% --- 1.4 CONFIGURAÇÕES DE SIMULAÇÃO E EXPORTAÇÃO ---
T_sim_ms  = 60;         % Tempo da simulação do degrau [ms]
f_min_Hz  = 10;         % Frequência inicial do Bode [Hz]
f_max_Hz  = 50e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva as 2 figuras em Figuras_P/

%% ========================================================================
%  2. MODELO SSA SOLAR (-Gvpvd) + ATRASO PWM DIGITAL (FT_td — AULA 07)
%  ========================================================================
D2   = 1 - D1;
f_sl = 0.5;
Vpv  = Vo * D2 / (1 + D1^2);
U    = [2.0 * Vpv / r_pv; Vo];
Kmat = diag([L12, L3, C1, CPV]);

A1 = [ 0,   0,      0,  1     ;
       0,  -R_load, 1,  1     ;
       0,  -1,      0,  0     ;
      -2,  -1,      0, -1/r_pv ];
B1 = [ 0,  0 ;
       0, -1 ;
       0,  0 ;
       1,  0 ];
A2 = [ 0,   0,     -f_sl,  f_sl  ;
       0,  -R_load, 0,     1     ;
       1,   0,      0,     0     ;
      -1,  -1,      0,    -1/r_pv ];
B2 = B1;

Am = D1*A1 + D2*A2;
Bm = D1*B1 + D2*B2;
X  = -Am \ (Bm * U);
Bd = Kmat \ ((A1 - A2)*X + (B1 - B2)*U);
An = Kmat \ Am;

Gvpvd_ctrl = ss(An, Bd, [0, 0, 0, -1], 0);  % -Gvpvd(s) -> ganho CC positivo!

% Atraso do modulador PWM triangular + controlador digital (td = 3*Ts/2)
Ts = 1 / fs;
td = 3 * Ts / 2;
[nump, denp] = pade(td, 1);
FT_td   = tf(nump, denp);
Gplanta = FT_td * Gvpvd_ctrl;

%% ========================================================================
%  3. VARREDURA AUTOMÁTICA DE K_dB (ESTILO AULA 07)
%  ========================================================================
K_vec = K_dB_min : passo_dB : K_dB_max;
N     = length(K_vec);

v_estavel = false(1, N);
v_GM_dB   = -Inf(1, N);
v_PM_deg  = -Inf(1, N);
v_tem_0dB = false(1, N);
v_ess     = 100 * ones(1, N);
v_Mp      = Inf(1, N);
v_Ts_ms   = Inf(1, N);

fprintf('Buscando o melhor ganho P entre %.1f dB e %.1f dB (%d pontos)...\n', ...
        K_dB_min, K_dB_max, N);

for i = 1:N
    Kp_i   = 10^(K_vec(i) / 20);
    FTMA_i = Kp_i * Gplanta;
    MF_i   = feedback(FTMA_i, 1, -1);

    if ~isstable(MF_i)
        continue;
    end

    v_estavel(i) = true;
    S = allmargin(FTMA_i);

    if isempty(S.GainMargin)
        v_GM_dB(i) = Inf;
    else
        v_GM_dB(i) = 20*log10(min(S.GainMargin));
    end

    if isempty(S.PhaseMargin)
        v_PM_deg(i)  = Inf;
        v_tem_0dB(i) = false;
    else
        v_PM_deg(i)  = min(S.PhaseMargin);
        v_tem_0dB(i) = true;
    end

    y_ss_i    = dcgain(MF_i);
    v_ess(i)  = abs(1 - y_ss_i) * 100;
    info_i    = stepinfo(MF_i, 'SettlingTimeThreshold', 0.02);
    v_Mp(i)   = info_i.Overshoot;
    v_Ts_ms(i)= info_i.SettlingTime * 1e3;
end

%% ========================================================================
%  4. SELEÇÃO AUTOMÁTICA DO MELHOR GANHO P
%  ========================================================================
% Prioridade 1: Estável + GM >= GM_min_dB + cruzamento real de 0 dB com PM >= PM_min_deg
cand_ideal = find(v_estavel & (v_GM_dB >= GM_min_dB) & v_tem_0dB & (v_PM_deg >= PM_min_deg));

% Prioridade 2 (fallback físico p/ P puro em Boost 4ª ordem): Estável + GM >= GM_min_dB
cand_gm    = find(v_estavel & (v_GM_dB >= GM_min_dB));

if ~isempty(cand_ideal)
    [~, pos] = min(v_ess(cand_ideal));
    idx_best = cand_ideal(pos);
    aviso_criterio = sprintf('Atendeu GM >= %.1f dB e PM >= %.1f° com menor ess.', GM_min_dB, PM_min_deg);
elseif ~isempty(cand_gm)
    [~, pos] = min(v_ess(cand_gm));
    idx_best = cand_gm(pos);
    aviso_criterio = sprintf(['Nenhum ganho P puro atinge PM >= %.0f° cruzando 0 dB (pico ressonante + RHPZ).\n' ...
                              '                    Selecionado o menor erro estacionário com GM >= %.1f dB.'], ...
                              PM_min_deg, GM_min_dB);
else
    error('Nenhum ganho na faixa [%.1f, %.1f] dB respeitou GM >= %.1f dB! Amplie K_dB_min.', ...
          K_dB_min, K_dB_max, GM_min_dB);
end

% Monta o melhor controlador P encontrado
K_best_dB = K_vec(idx_best);
Kp_best   = 10^(K_best_dB / 20);
Gc_best   = tf(Kp_best, 1);
FTMA_best = Gc_best * Gplanta;
MF_best   = feedback(FTMA_best, 1, -1);

S_best = allmargin(FTMA_best);
[gm_b, ig] = min(S_best.GainMargin);  GM_best = 20*log10(gm_b); f_cg_b = S_best.GMFrequency(ig)/(2*pi);
if isempty(S_best.PhaseMargin)
    PM_best = Inf; f_cf_b = NaN;
else
    [PM_best, ip] = min(S_best.PhaseMargin); f_cf_b = S_best.PMFrequency(ip)/(2*pi);
end
y_ss_best = dcgain(MF_best);
ess_best  = abs(1 - y_ss_best) * 100;
info_best = stepinfo(MF_best, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO DA BUSCA AUTOMÁTICA — MELHOR CONTROLADOR P (PIOR CASO CCM)\n');
fprintf('=========================================================================\n');
fprintf('  Critério        : %s\n', aviso_criterio);
fprintf('  Melhor Ganho    : K_dB = %.2f dB  (Kp = %.6f)\n', K_best_dB, Kp_best);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
if isfinite(PM_best)
    fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.1f Hz)\n', PM_best, f_cf_b);
else
    fprintf('  Margem de Fase  : PM   = Inf (sem cruzamento de 0 dB)\n');
end
fprintf('  Valor Final     : y_ss = %.4f  (Erro estacionário ess = %.2f%%)\n', y_ss_best, ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);
fprintf('  Undershoot      : %.2f%%\n', info_best.Undershoot);
fprintf('=========================================================================\n');

%% ========================================================================
%  5. FIGURA 1 DE 2: DIAGRAMA DE BODE DA FTMA COM MARGENS (ESTILO AULA 07)
%  ========================================================================
options = bodeoptions;
options.FreqUnits     = 'Hz';
options.PhaseMatching = 'on';
options.Grid          = 'on';
options.XLim          = {[f_min_Hz, f_max_Hz]};
options.Title.String  = sprintf('Diagrama de Bode (ME) - Controlador P (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'Controlador P (Automatico) - Diagrama de Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA_best, options);
try
    showCharacteristic(h_bode, 'AllStabilityMargins');
catch
end

%% ========================================================================
%  6. FIGURA 2 DE 2: RESPOSTA AO DEGRAU UNITÁRIO (0 -> 1) COM MENU INTERATIVO
%  ========================================================================
%  Usando stepplot (Control System Toolbox): clique com o botão direito ->
%  Characteristics -> Peak Response / Settling Time / Rise Time / Steady State!
opts_s = timeoptions;
opts_s.Grid         = 'on';
opts_s.TimeUnits    = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador P (K = %.2f dB | ess = %.1f%% | Mp = %.1f%% | Ts = %.1f ms)', ...
                              K_best_dB, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'Controlador P (Automatico) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF_best, T_sim_ms*1e-3, opts_s);
try
    showCharacteristic(h_step, 'PeakResponse');
    showCharacteristic(h_step, 'SettlingTime');
    showCharacteristic(h_step, 'SteadyState');
catch
end

%% ========================================================================
%  7. SALVAMENTO DAS 2 FIGURAS EM PNG
%  ========================================================================
if salvarPNG
    pasta = fullfile(pwd, 'Figuras_P');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, fullfile(pasta, 'P_02_Automatico_Bode.png'),   'Resolution', 300);
    exportgraphics(fig2, fullfile(pasta, 'P_02_Automatico_Degrau.png'), 'Resolution', 300);
    fprintf('  [OK] Figuras salvas em: %s\n', pasta);
end

%% ========================================================================
%  FUNÇÃO AUXILIAR LOCAL — FORMATAÇÃO DAS MARGENS NO TÍTULO
%  ========================================================================
function txt = montar_str_margens(S)
    nG = numel(S.GainMargin);
    nP = numel(S.PhaseMargin);
    nMax = max(nG, nP);
    partes = {};
    if nMax == 0
        txt = 'Mg = Inf | Mf = Inf';
        return;
    end
    for k = 1:nMax
        if k <= nG
            partes{end+1} = sprintf('Mg%d = %.1f dB', k, 20*log10(S.GainMargin(k))); %#ok<AGROW>
        end
        if k <= nP
            partes{end+1} = sprintf('Mf%d = %.1f°', k, S.PhaseMargin(k)); %#ok<AGROW>
        end
    end
    if nG == 0, partes = [{'Mg = Inf'}, partes]; end
    if nP == 0, partes{end+1} = 'Mf = Inf'; end
    txt = strjoin(partes, ' | ');
end
