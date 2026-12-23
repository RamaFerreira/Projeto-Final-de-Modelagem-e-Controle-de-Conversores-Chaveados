% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : I_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA do melhor Controlador I em Malha Simples
%              sobre -Gvpvd(s) no PIOR CASO CCM da Malha Externa, varrendo
%              K_dB e escolhendo o controlador MAIS RÁPIDO (menor Ts) que
%              cumpre os 4 portões (Estável, GM, PM, Mp e ess = 0%).
%              Gera APENAS 2 figuras interativas (bodeplot + stepplot):
%                Fig. 1 -> Diagrama de Bode (ME) com todas as margens
%                Fig. 2 -> Degrau Unitário (ME) em Malha Fechada
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
% --- 1.1 FAIXA DE BUSCA DO GANHO INTEGRAL K_dB (Gc = 10^(K_dB/20) / s) ---
K_dB_min  = -100.0;      % Menor ganho testado [dB]
K_dB_max  =  100.0;      % Maior ganho testado [dB] (instabiliza em +1,99 dB)
passo_dB  =   0.1;      % Passo da varredura [dB]

% --- 1.2 CRITÉRIOS DE PROJETO (HIERARQUIA DOS 4 PORTÕES) ---
GM_min_dB  = 6.0;      % Margem de Ganho mínima [dB] (10 dB = robusto; 6 dB = mais rápido)
PM_min_deg = 60.0;      % Margem de Fase mínima [graus] (padrão >= 60°)
Mp_max_pct =  2.0;      % Sobressinal máximo aceitável [%]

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
T_sim_ms  = 100;        % Tempo da simulação do degrau [ms]
f_min_Hz  = 1;          % Frequência inicial do Bode [Hz]
f_max_Hz  = 50e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva as 2 figuras em Figuras_I/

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
s       = tf('s');
Gplanta = (1 / s) * FT_td * Gvpvd_ctrl;   % Planta já com o integrador 1/s

%% ========================================================================
%  3. VARREDURA AUTOMÁTICA DE K_dB (ESTILO AULA 07)
%  ========================================================================
K_vec = K_dB_min : passo_dB : K_dB_max;
N     = length(K_vec);

v_estavel = false(1, N);
v_GM_dB   = -Inf(1, N);
v_PM_deg  = -Inf(1, N);
v_Mp      = Inf(1, N);
v_Ts_ms   = Inf(1, N);
v_Under   = Inf(1, N);

fprintf('Buscando o melhor ganho I entre %.1f dB e %.1f dB (%d pontos)...\n', ...
        K_dB_min, K_dB_max, N);

for i = 1:N
    Ki_i   = 10^(K_vec(i) / 20);
    FTMA_i = Ki_i * Gplanta;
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
        v_PM_deg(i) = Inf;
    else
        v_PM_deg(i) = min(S.PhaseMargin);
    end

    info_i     = stepinfo(MF_i, 'SettlingTimeThreshold', 0.02);
    v_Mp(i)    = info_i.Overshoot;
    v_Ts_ms(i) = info_i.SettlingTime * 1e3;
    v_Under(i) = info_i.Undershoot;
end

%% ========================================================================
%  4. SELEÇÃO AUTOMÁTICA PELOS 4 PORTÕES (ESTÁVEL + GM + PM + Mp -> MENOR Ts)
%  ========================================================================
cand = find(v_estavel & (v_GM_dB >= GM_min_dB) & (v_PM_deg >= PM_min_deg) & (v_Mp <= Mp_max_pct));

if isempty(cand)
    error(['Nenhum ganho na faixa [%.1f, %.1f] dB atendeu GM >= %.1f dB, PM >= %.1f° e Mp <= %.1f%%. ' ...
           'Relaxe um dos critérios ou amplie K_dB_min.'], ...
           K_dB_min, K_dB_max, GM_min_dB, PM_min_deg, Mp_max_pct);
end

% Como ess = 0% em todos os candidatos, escolhe o MAIS RÁPIDO (menor Ts)!
[~, pos] = min(v_Ts_ms(cand));
idx_best = cand(pos);

% Monta o melhor controlador I encontrado
K_best_dB = K_vec(idx_best);
Ki_best   = 10^(K_best_dB / 20);
Gc_best   = Ki_best / s;
FTMA_best = Gc_best * FT_td * Gvpvd_ctrl;
MF_best   = feedback(FTMA_best, 1, -1);

S_best = allmargin(FTMA_best);
[gm_b, ig] = min(S_best.GainMargin);  GM_best = 20*log10(gm_b); f_cg_b = S_best.GMFrequency(ig)/(2*pi);
[PM_best, ip] = min(S_best.PhaseMargin); f_cf_b = S_best.PMFrequency(ip)/(2*pi);

y_ss_best = dcgain(MF_best);
ess_best  = abs(1 - y_ss_best) * 100;
info_best = stepinfo(MF_best, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO DA BUSCA AUTOMÁTICA — MELHOR CONTROLADOR I (PIOR CASO CCM)\n');
fprintf('=========================================================================\n');
fprintf('  Critérios       : GM >= %.1f dB | PM >= %.1f° | Mp <= %.1f%% | Menor Ts\n', ...
        GM_min_dB, PM_min_deg, Mp_max_pct);
fprintf('  Candidatos OK   : %d de %d ganhos testados\n', numel(cand), N);
fprintf('  Melhor Ganho    : K_dB = %.2f dB  (Ki = %.6f)\n', K_best_dB, Ki_best);
fprintf('  Controlador     : Gc(s) = %.6f / s\n', Ki_best);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.2f Hz)\n', PM_best, f_cf_b);
fprintf('  Valor Final     : y_ss = %.4f  (Erro estacionário ess = %.2f%%)\n', y_ss_best, ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);
fprintf('  Undershoot      : %.2f%%\n', info_best.Undershoot);
fprintf('=========================================================================\n');

%% ========================================================================
%  5. FIGURA 1 DE 2: DIAGRAMA DE BODE DA FTMA COM MARGENS
%  ========================================================================
options = bodeoptions;
options.FreqUnits     = 'Hz';
options.PhaseMatching = 'on';
options.Grid          = 'on';
options.XLim          = {[f_min_Hz, f_max_Hz]};
options.Title.String  = sprintf('Diagrama de Bode (ME) - Controlador I (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'Controlador I (Automatico) - Diagrama de Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA_best, options);
try
    showCharacteristic(h_bode, 'AllStabilityMargins');
catch
end

%% ========================================================================
%  6. FIGURA 2 DE 2: RESPOSTA AO DEGRAU UNITÁRIO (0 -> 1) COM MENU INTERATIVO
%  ========================================================================
opts_s = timeoptions;
opts_s.Grid         = 'on';
opts_s.TimeUnits    = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador I (K = %.2f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                              K_best_dB, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'Controlador I (Automatico) - Degrau Unitario (MF)', ...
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
    pasta = fullfile(pwd, 'Figuras_I');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, fullfile(pasta, 'I_02_Automatico_Bode.png'),   'Resolution', 300);
    exportgraphics(fig2, fullfile(pasta, 'I_02_Automatico_Degrau.png'), 'Resolution', 300);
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
