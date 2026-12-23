% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : ME_P_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA do melhor Controlador P na Malha Externa de
%              Tensão FV com MI_PI Robusto fechado (lido de Vencedor_MI_PI.mat),
%              respeitando desacoplamento fc_e <= 150 Hz, GM >= 6 dB e PM >= 60°.
%              Gera 2 figuras interativas (bodeplot + stepplot).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
K_dB_min   = -48.0;     % Menor ganho testado [dB]
K_dB_max   = -18.0;     % Maior ganho testado [dB]
passo_dB   =   0.1;     % Passo da varredura [dB]

GM_min_dB  =   6.0;     % Margem de Ganho mínima [dB]
PM_min_deg =  60.0;     % Margem de Fase mínima [graus]

% --- Carrega automaticamente o Vencedor MI_PI (ou usa fallback idêntico) ---
[Kp_i, Ki_i, fc_i_ref] = carregar_vencedor_MI_PI();
fc_max_Hz  = fc_i_ref / 10;  % Desacoplamento clássico >= 10x (1 década abaixo de fc_i)

% --- Pior Caso CCM da Malha Externa (Gvpvd) ---
L12    = 612e-6;        % [H] (-10%)
L3     = 4.23e-3;       % [H] (-10%)
C1     = 4.23e-6;       % [F] (-10%)
CPV    = 517e-6;        % [F] (+10%)
r_pv   = 6.320;         % [Ohm]
D1     = 0.9000;        % [-]
Vo     = 400.0;         % [V]
R_load = 0.10;          % [Ohm]
fs     = 50e3;          % [Hz]

T_sim_ms  = 30;         % Janela do degrau [ms]
f_min_Hz  = 1;          % Frequência inicial do Bode [Hz]
f_max_Hz  = 10e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva em Figuras_ME_P/

%% ========================================================================
%  2. PLANTA EQUIVALENTE VISTA PELA MALHA EXTERNA (COM MI_PI FECHADA)
%  ========================================================================
G_ext = planta_externa_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, fs, Kp_i, Ki_i);

%% ========================================================================
%  3. VARREDURA AUTOMÁTICA DE K_dB (MENOR ess COM DESACOPLAMENTO)
%  ========================================================================
K_vec = K_dB_min : passo_dB : K_dB_max;
N     = length(K_vec);

v_ok = false(1, N); v_GM = -Inf(1, N); v_PM = -Inf(1, N);
v_fc = Inf(1, N);   v_ess = 100*ones(1, N);

fprintf('Buscando o melhor ME_P (MI_PI: Kp_i=%.6f, Ki_i=%.4f | fc <= %.0f Hz | GM >= %.0f dB | PM >= %.0f°)...\n', ...
        Kp_i, Ki_i, fc_max_Hz, GM_min_dB, PM_min_deg);

for i = 1:N
    FTMA_i = 10^(K_vec(i)/20) * G_ext;
    MF_i   = feedback(FTMA_i, 1, -1);
    if ~isstable(MF_i), continue; end
    v_ok(i) = true;
    S = allmargin(FTMA_i);
    if ~isempty(S.GainMargin), v_GM(i) = 20*log10(min(S.GainMargin)); else, v_GM(i) = Inf; end
    if ~isempty(S.PhaseMargin)
        v_PM(i) = min(S.PhaseMargin);
        v_fc(i) = max(S.PMFrequency) / (2*pi);  % Verifica TODOS os cruzamentos de 0 dB!
    else
        v_PM(i) = Inf; v_fc(i) = 0;
    end
    v_ess(i) = abs(1 - dcgain(MF_i)) * 100;
end

cand = find(v_ok & (v_GM >= GM_min_dB) & (v_PM >= PM_min_deg) & (v_fc <= fc_max_Hz));
if isempty(cand)
    error('Nenhum ganho ME_P atendeu os critérios!');
end

[~, pos]  = min(v_ess(cand));
idx_best  = cand(pos);
K_best_dB = K_vec(idx_best);
Kp_best   = 10^(K_best_dB / 20);
FTMA_best = Kp_best * G_ext;
MF_best   = feedback(FTMA_best, 1, -1);

S_best = allmargin(FTMA_best);
[GM_best, f_cg_b, PM_best, f_cf_b] = extrair_margens(S_best);
y_ss      = dcgain(MF_best);
ess_best  = abs(1 - y_ss) * 100;
t_eval    = linspace(0, T_sim_ms*1e-3, 3000);
[y_b, t_b] = step(MF_best, t_eval);
info_best = stepinfo(y_b, t_b, y_ss, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO AUTOMÁTICO — MELHOR ME_P (PIOR CASO CCM, MI_PI FECHADA)\n');
fprintf('=========================================================================\n');
fprintf('  MI_PI Usado     : Kp_i = %.6f | Ki_i = %.4f (fc_i = %.0f Hz)\n', Kp_i, Ki_i, fc_i_ref);
fprintf('  Candidatos OK   : %d ganhos válidos\n', numel(cand));
fprintf('  Melhor Ganho    : K_dB = %.2f dB  (Kp_e = %.6f A/V)\n', K_best_dB, Kp_best);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.1f Hz)\n', PM_best, f_cf_b);
fprintf('  Erro Estac.     : ess  = %.2f%%  [REPROVADO: P puro não zera erro!]\n', ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);
fprintf('=========================================================================\n');

%% ========================================================================
%  4. FIGURAS INTERATIVAS (BODE + STEP)
%  ========================================================================
pasta = fullfile(pwd, 'Figuras_ME_P');
if salvarPNG && ~exist(pasta, 'dir'), mkdir(pasta); end

options = bodeoptions;
options.FreqUnits = 'Hz'; options.PhaseMatching = 'on'; options.Grid = 'on';
options.XLim = {[f_min_Hz, f_max_Hz]};
options.Title.String = sprintf('Diagrama de Bode (ME) - Controlador P (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'ME Controlador P (Automatico) - Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA_best, options);
try showCharacteristic(h_bode, 'AllStabilityMargins'); catch, end
if salvarPNG
    salvar_figura_segura(fig1, fullfile(pasta, 'ME_P_02_Automatico_Bode.png'));
end

opts_s = timeoptions;
opts_s.Grid = 'on'; opts_s.TimeUnits = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador P (K = %.2f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                              K_best_dB, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'ME Controlador P (Automatico) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF_best, T_sim_ms*1e-3, opts_s);
try
    showCharacteristic(h_step, 'PeakResponse');
    showCharacteristic(h_step, 'SettlingTime');
    showCharacteristic(h_step, 'SteadyState');
catch
end
if salvarPNG
    salvar_figura_segura(fig2, fullfile(pasta, 'ME_P_02_Automatico_Degrau.png'));
    fprintf('  [OK] Figuras salvas em: %s\n', pasta);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function [Kp_i, Ki_i, fc_i] = carregar_vencedor_MI_PI()
    arq = fullfile(fileparts(mfilename('fullpath')), '..', '..', ...
                   'Controle_01___Malha_Interta', 'Controlador_03___Tipo_PI', 'Vencedor_MI_PI.mat');
    if exist(arq, 'file')
        D = load(arq);
        Kp_i = D.Kp_i; Ki_i = D.Ki_i;
        if isfield(D, 'fc_i'), fc_i = D.fc_i; else, fc_i = 3238; end
        fprintf('  [SYNC] MI_PI carregado de Vencedor_MI_PI.mat (Kp_i=%.6f | Ki_i=%.4f)\n', Kp_i, Ki_i);
    else
        Kp_i = 0.060256; Ki_i = 39.3426; fc_i = 3238;
        fprintf('  [SYNC] Usando MI_PI Robusto padrão (Kp_i=%.6f | Ki_i=%.4f)\n', Kp_i, Ki_i);
    end
end

function G_ext = planta_externa_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, fs, Kp_i, Ki_i)
    D2 = 1 - D1; f_sl = 0.5;
    Vpv = Vo * D2 / (1 + D1^2); U = [2.0 * Vpv / r_pv; Vo];
    Kmat = diag([L12, L3, C1, CPV]);
    A1 = [0, 0, 0, 1; 0, -R_load, 1, 1; 0, -1, 0, 0; -2, -1, 0, -1/r_pv];
    B1 = [0, 0; 0, -1; 0, 0; 1, 0];
    A2 = [0, 0, -f_sl, f_sl; 0, -R_load, 0, 1; 1, 0, 0, 0; -1, -1, 0, -1/r_pv];
    Am = D1*A1 + D2*A2; Bm = D1*B1 + D2*B1;
    X  = -Am \ (Bm * U);
    An = Kmat \ Am; Bd = Kmat \ ((A1 - A2)*X);

    sys_conv = ss(An, Bd, [1, 0, 0, 0; 0, 0, 0, -1], [0; 0]);
    Ts = 1 / fs; td = 3 * Ts / 2;
    [nump, denp] = pade(td, 1);
    FT_td = ss(tf(nump, denp));
    s     = tf('s');
    Gc_i  = ss(Kp_i + Ki_i / s);

    L_simo  = sys_conv * FT_td * Gc_i;
    CL_simo = feedback(L_simo, 1, 1, 1, -1);
    G_ext   = minreal(CL_simo(2, 1), 1e-6);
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

function salvar_figura_segura(fig, arq)
    drawnow;
    if ~isgraphics(fig)
        warning('Figura fechada antes do salvamento: %s', arq);
        return;
    end
    try
        exportgraphics(fig, arq, 'Resolution', 300);
    catch
        print(fig, arq, '-dpng', '-r300');
    end
end
