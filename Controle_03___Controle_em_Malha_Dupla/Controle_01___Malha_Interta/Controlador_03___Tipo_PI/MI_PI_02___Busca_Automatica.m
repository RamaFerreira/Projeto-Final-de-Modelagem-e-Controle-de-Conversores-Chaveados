% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : MI_PI_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA 2D do melhor Controlador PI ROBUSTO da
%              Malha Interna de Corrente (VENCEDOR MI_PI) garantindo:
%                (1) Estabilidade simultânea nos 3 CENÁRIOS CCM:
%                    Pior Caso MI (D=0,779) | Nominal (D=0,825) | Pior Caso ME (D=0,900)
%                (2) Desempenho no Pior Caso MI: GM, PM, Mp, fc_min -> menor Ts
%              Salva 'Vencedor_MI_PI.mat' para uso automático na Malha Externa!
%              Gera exatamente as 2 figuras interativas (Bode + Degrau).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
% --- 1.1 Grade de Busca do PI Interno (fz_i, K_dB) ---
fz_min_Hz  =  50.0;     % Menor zero fz testado [Hz]
fz_max_Hz  = 250.0;     % Maior zero fz testado [Hz]
N_fz       =  45;       % Quantidade de zeros fz (espaçamento logarítmico)
K_dB_min   = -27.0;     % Menor ganho K_dB testado [dB]
K_dB_max   = -22.0;     % Maior ganho K_dB testado [dB]
passo_dB   =   0.1;     % Passo da varredura de ganho [dB]

% --- 1.2 Critérios de Projeto (Malha Interna Robusta nos 3 Cenários) ---
%  NOTA FÍSICA: Para estabilizar AMBOS os extremos (D=0,779 e D=0,900) com
%  fc_i > 1,5 kHz, o atraso PWM (30 us) impõe teto físico de PM <= 53,5° e
%  piso físico de Mp >= 11,2%. Na Malha Externa (Vg), mantemos PM >= 60° e Mp <= 2%!
GM_min_dB  =    6.0;    % Margem de Ganho mínima [dB]
PM_min_deg =   50.0;    % Margem de Fase mínima [graus] (teto físico nos 3 cenários: ~53,5°)
Mp_max_pct =   13.0;    % Sobressinal máximo [%]        (piso físico nos 3 cenários: ~11,2%)
fc_min_Hz  = 1500.0;    % Banda mínima da MI [Hz] (garante desacoplamento >= 10x da ME!)
Re_max_lim =   -2.0;    % Margem mínima de amortecimento nos 3 cenários [rad/s]

% --- 1.3 Parâmetros Comuns do Conversor ---
Vo     = 400.0;         % Barramento CC [V]
R_load = 0.10;          % Resistência de desacoplamento [Ohm]
fs     = 50e3;          % Frequência de chaveamento [Hz]

% --- 1.4 Visualização e Exportação ---
T_sim_ms  = 25;         % Janela do degrau [ms]
f_min_Hz  = 10;         % Frequência inicial do Bode [Hz]
f_max_Hz  = 50e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva as 2 figuras em Figuras_MI_PI/
salvarMAT = true;       % true = salva Vencedor_MI_PI.mat p/ Malha Externa

%% ========================================================================
%  2. MODELOS SSA SOLAR (GiL12d) NOS 3 CENÁRIOS + ATRASO PWM DIGITAL (FT_td)
%  ========================================================================
Ts = 1 / fs; td = 3 * Ts / 2;
[nump, denp] = pade(td, 1);
FT_td = tf(nump, denp);
s     = tf('s');

% Cenário 1: Pior Caso CCM da Malha Interna (D = 0,779 | Vpv = 55,0 V)
G_PiorMI = FT_td * planta_giL12d(748e-6, 5.17e-3, 4.23e-6, 517e-6, 6.320,     0.7790,   Vo, R_load);

% Cenário 2: Caso Nominal STC (D = 0,825 | Vpv = 41,7 V)
G_Nom    = FT_td * planta_giL12d(680e-6, 4.70e-3, 4.70e-6, 470e-6, 41.7/13.2, 0.824825, Vo, R_load);

% Cenário 3: Pior Caso CCM da Malha Externa (D = 0,900 | Vpv = 22,1 V)
G_PiorME = FT_td * planta_giL12d(612e-6, 4.23e-3, 4.23e-6, 517e-6, 6.320,     0.9000,   Vo, R_load);

%% ========================================================================
%  3. BUSCA AUTOMÁTICA 2D ROBUSTA NOS 3 CENÁRIOS
%  ========================================================================
fz_vec = logspace(log10(fz_min_Hz), log10(fz_max_Hz), N_fz);
K_vec  = K_dB_min : passo_dB : K_dB_max;
t_eval = linspace(0, 0.05, 3000);   % Vetor explícito (precisão exata no stepinfo)

melhor.Ts_ms = Inf;
melhor.achou = false;
total_ok     = 0;
min_Mp_visto = Inf;
max_PM_visto = -Inf;

fprintf('Buscando o melhor MI_PI ROBUSTO (3 cenários: D=0,779 | 0,825 | 0,900)...\n');
fprintf('  Grade: %d zeros [%.0f -> %.0f Hz] x %d ganhos [%.1f -> %.1f dB]\n', ...
        N_fz, fz_min_Hz, fz_max_Hz, numel(K_vec), K_dB_min, K_dB_max);

for j = 1:N_fz
    fz_j  = fz_vec(j);
    wz_j  = 2 * pi * fz_j;
    C_base = (s + wz_j) / s;

    Gbase_MI  = C_base * G_PiorMI;
    Gbase_Nom = C_base * G_Nom;
    Gbase_ME  = C_base * G_PiorME;

    for i = 1:numel(K_vec)
        K_i  = K_vec(i);
        Klin = 10^(K_i / 20);

        % --- PORTÃO 0: Estabilidade simultânea nos 3 CENÁRIOS ---
        MF_ME  = feedback(Klin * Gbase_ME,  1, -1);
        if max(real(pole(MF_ME)))  >= Re_max_lim, continue; end

        MF_Nom = feedback(Klin * Gbase_Nom, 1, -1);
        if max(real(pole(MF_Nom))) >= Re_max_lim, continue; end

        FTMA_i = Klin * Gbase_MI;
        MF_MI  = feedback(FTMA_i, 1, -1);
        if max(real(pole(MF_MI)))  >= Re_max_lim, continue; end

        % --- PORTÕES 1 & 2: Margens e Banda no Pior Caso MI ---
        S = allmargin(FTMA_i);
        if isempty(S.GainMargin) || isempty(S.PhaseMargin), continue; end
        GM_i = 20 * log10(min(S.GainMargin));
        PM_i = min(S.PhaseMargin);
        fc_i = max(S.PMFrequency) / (2*pi);

        if (GM_i < GM_min_dB - 1e-3) || (fc_i < fc_min_Hz), continue; end
        max_PM_visto = max(max_PM_visto, PM_i);

        % --- PORTÃO 3: Sobressinal no Pior Caso MI ---
        [y_i, t_i] = step(MF_MI, t_eval);
        info_i     = stepinfo(y_i, t_i, 1.0, 'SettlingTimeThreshold', 0.02);
        min_Mp_visto = min(min_Mp_visto, info_i.Overshoot);

        if (PM_i < PM_min_deg) || (info_i.Overshoot > Mp_max_pct), continue; end

        total_ok = total_ok + 1;
        Ts_i = info_i.SettlingTime * 1e3;
        if Ts_i < melhor.Ts_ms
            melhor.achou = true;
            melhor.fz_Hz = fz_j;
            melhor.K_dB  = K_i;
            melhor.Ts_ms = Ts_i;
        end
    end
end

if ~melhor.achou
    error(['Nenhum MI_PI robusto nos 3 cenários atendeu PM >= %.1f° e Mp <= %.1f%%!\n' ...
           '  Limites físicos vistos na faixa estável: PM_máx = %.1f° | Mp_mín = %.1f%%.\n' ...
           '  Ajuste PM_min_deg ou Mp_max_pct acima desses pisos físicos.'], ...
          PM_min_deg, Mp_max_pct, max_PM_visto, min_Mp_visto);
end

%% ========================================================================
%  4. RECONSTRUÇÃO E RELATÓRIO COMPLETO NOS 3 CENÁRIOS
%  ========================================================================
fz_i   = melhor.fz_Hz;
wz_i   = 2 * pi * fz_i;
K_dB_i = melhor.K_dB;
Kp_i   = 10^(K_dB_i / 20);
Ki_i   = Kp_i * wz_i;

Gc_i      = Kp_i * (s + wz_i) / s;
FTMA_best = Gc_i * G_PiorMI;
MF_best   = feedback(FTMA_best, 1, -1);

S_best = allmargin(FTMA_best);
[GM_best, f_cg_b, PM_best, fc_i] = extrair_margens(S_best);
ess_best   = abs(1 - dcgain(MF_best)) * 100;
[y_b, t_b] = step(MF_best, t_eval);
info_best  = stepinfo(y_b, t_b, 1.0, 'SettlingTimeThreshold', 0.02);

% Checagem final nos outros 2 cenários
MF_nom_b = feedback(Gc_i * G_Nom,    1, -1);
MF_pme_b = feedback(Gc_i * G_PiorME, 1, -1);

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO AUTOMÁTICO — VENCEDOR MI_PI ROBUSTO (ESTÁVEL NOS 3 CENÁRIOS)\n');
fprintf('=========================================================================\n');
fprintf('  Critérios MI    : GM >= %.1f dB | PM >= %.1f° | Mp <= %.1f%% | fc >= %.0f Hz\n', ...
        GM_min_dB, PM_min_deg, Mp_max_pct, fc_min_Hz);
fprintf('  Candidatos OK   : %d combinações robustas válidas\n', total_ok);
fprintf('  Melhor MI_PI    : fz_i = %.1f Hz | K_dB = %.2f dB\n', fz_i, K_dB_i);
fprintf('  Forma Paralela  : Kp_i = %.6f | Ki_i = %.4f\n', Kp_i, Ki_i);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.1f Hz)\n', PM_best, fc_i);
fprintf('  Erro Estac.     : ess  = %.2f%%\n', ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);
fprintf('-------------------------------------------------------------------------\n');
fprintf('  VERIFICAÇÃO DE ESTABILIDADE NOS 3 CENÁRIOS (max Re(polo) < 0):\n');
fprintf('    (1) Pior Caso MI (D=0,779) : ESTÁVEL (max Re = %+.2f rad/s)\n', max(real(pole(MF_best))));
fprintf('    (2) Nominal STC  (D=0,825) : ESTÁVEL (max Re = %+.2f rad/s)\n', max(real(pole(MF_nom_b))));
fprintf('    (3) Pior Caso ME (D=0,900) : ESTÁVEL (max Re = %+.2f rad/s)\n', max(real(pole(MF_pme_b))));
fprintf('=========================================================================\n');

%% ========================================================================
%  5. FIGURAS INTERATIVAS (BODE + STEP — MESMO PADRÃO DOS SLIDES)
%  ========================================================================
options = bodeoptions;
options.FreqUnits = 'Hz'; options.PhaseMatching = 'on'; options.Grid = 'on';
options.XLim = {[f_min_Hz, f_max_Hz]};
options.Title.String = sprintf('Diagrama de Bode (MI) - Controlador PI (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'MI Controlador PI Robusto (Automatico) - Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA_best, options);
try showCharacteristic(h_bode, 'AllStabilityMargins'); catch, end

opts_s = timeoptions;
opts_s.Grid = 'on'; opts_s.TimeUnits = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (MI) - Controlador PI (fz = %.0f Hz | K = %.2f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                              fz_i, K_dB_i, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'MI Controlador PI Robusto (Automatico) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF_best, T_sim_ms*1e-3, opts_s);
try
    showCharacteristic(h_step, 'PeakResponse');
    showCharacteristic(h_step, 'SettlingTime');
    showCharacteristic(h_step, 'SteadyState');
catch
end

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_MI_PI');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, fullfile(pasta, 'MI_PI_02_Automatico_Bode.png'),   'Resolution', 300);
    exportgraphics(fig2, fullfile(pasta, 'MI_PI_02_Automatico_Degrau.png'), 'Resolution', 300);
    fprintf('  [OK] Figuras salvas em: %s\n', pasta);
end

if salvarMAT
    arq_mat = fullfile(pwd, 'Vencedor_MI_PI.mat');
    save(arq_mat, 'Kp_i', 'Ki_i', 'fz_i', 'K_dB_i', 'Gc_i', 'fc_i', 'GM_best', 'PM_best');
    fprintf('  [OK] Vencedor MI_PI salvo em: %s\n', arq_mat);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function sys = planta_giL12d(L12, L3, C1, CPV, r_pv, D1, Vo, R_load)
    D2 = 1 - D1; f_sl = 0.5;
    Vpv = Vo * D2 / (1 + D1^2); U = [2.0 * Vpv / r_pv; Vo];
    Kmat = diag([L12, L3, C1, CPV]);
    A1 = [0, 0, 0, 1; 0, -R_load, 1, 1; 0, -1, 0, 0; -2, -1, 0, -1/r_pv];
    B1 = [0, 0; 0, -1; 0, 0; 1, 0];
    A2 = [0, 0, -f_sl, f_sl; 0, -R_load, 0, 1; 1, 0, 0, 0; -1, -1, 0, -1/r_pv];
    Am = D1*A1 + D2*A2; Bm = D1*B1 + D2*B1;
    X  = -Am \ (Bm * U);
    sys = ss(Kmat \ Am, Kmat \ ((A1 - A2)*X), [1, 0, 0, 0], 0);
end

function [GM_dB, f_cg, PM_deg, f_cf] = extrair_margens(S)
    if isempty(S.GainMargin), GM_dB = Inf; f_cg = NaN;
    else, [gm, ig] = min(S.GainMargin); GM_dB = 20*log10(gm); f_cg = S.GMFrequency(ig)/(2*pi); end
    if isempty(S.PhaseMargin), PM_deg = Inf; f_cf = NaN;
    else, [PM_deg, ip] = min(S.PhaseMargin); f_cf = S.PMFrequency(ip)/(2*pi); end
end

function txt = montar_str_margens(S)
    nG = numel(S.GainMargin); nP = numel(S.PhaseMargin); nMax = max(nG, nP);
    if nMax == 0, txt = 'Mg = Inf | Mf = Inf'; return; end
    partes = {};
    for k = 1:nMax
        if k <= nG, partes{end+1} = sprintf('Mg%d = %.1f dB', k, 20*log10(S.GainMargin(k))); end %#ok<AGROW>
        if k <= nP, partes{end+1} = sprintf('Mf%d = %.1f°', k, S.PhaseMargin(k)); end %#ok<AGROW>
    end
    if nG == 0, partes = [{'Mg = Inf'}, partes]; end
    if nP == 0, partes{end+1} = 'Mf = Inf'; end
    txt = strjoin(partes, ' | ');
end
