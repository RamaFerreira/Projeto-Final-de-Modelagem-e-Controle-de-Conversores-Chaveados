% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : ME_PI_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA 2D do melhor Controlador PI (VENCEDOR da
%              Malha Externa de Tensão FV) sobre G_ext(s) com MI_PI Robusto
%              fechado (lido de Vencedor_MI_PI.mat), cumprindo os 4 portões:
%              GM >= 6 dB, PM >= 60°, Mp <= 2%, fc_e <= 150 Hz -> menor Ts.
%              Salva 'Vencedor_ME_PI.mat' para Validação Final!
%              Gera 2 figuras interativas (bodeplot + stepplot).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
fz_min_Hz  =  15.0;     % Menor zero fz_e testado [Hz]
fz_max_Hz  = 250.0;     % Maior zero fz_e testado [Hz]
N_fz       =  45;       % Quantidade de zeros fz_e (espaçamento logarítmico)
K_dB_min   = -45.0;     % Menor ganho K_e testado [dB]
K_dB_max   = -22.0;     % Maior ganho K_e testado [dB]
passo_dB   =   0.2;     % Passo da varredura de ganho [dB]

GM_min_dB  =   6.0;     % Margem de Ganho mínima [dB]
PM_min_deg =  60.0;     % Margem de Fase mínima [graus]
Mp_max_pct =   2.0;     % Sobressinal máximo [%]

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

T_sim_ms  = 50;         % Janela do degrau [ms]
f_min_Hz  = 1;          % Frequência inicial do Bode [Hz]
f_max_Hz  = 10e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva em Figuras_ME_PI/
salvarMAT = true;       % true = salva Vencedor_ME_PI.mat p/ Validação Final

%% ========================================================================
%  2. PLANTA EQUIVALENTE VISTA PELA MALHA EXTERNA (COM MI_PI FECHADA)
%  ========================================================================
G_ext = planta_externa_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, fs, Kp_i, Ki_i);
s     = tf('s');

%% ========================================================================
%  3. BUSCA AUTOMÁTICA 2D EM (fz_e, K_dB)
%  ========================================================================
fz_vec = logspace(log10(fz_min_Hz), log10(fz_max_Hz), N_fz);
K_vec  = K_dB_min : passo_dB : K_dB_max;
t_eval = linspace(0, 0.20, 3000);

melhor.Ts_ms = Inf;
melhor.achou = false;
total_ok     = 0;

fprintf('Buscando o melhor ME_PI (fc <= %.0f Hz | GM >= %.0f dB | PM >= %.0f° | Mp <= %.1f%%)...\n', ...
        fc_max_Hz, GM_min_dB, PM_min_deg, Mp_max_pct);

for j = 1:N_fz
    fz_j  = fz_vec(j);
    wz_j  = 2 * pi * fz_j;
    Gbase = ((s + wz_j) / s) * G_ext;

    for i = 1:numel(K_vec)
        K_i    = K_vec(i);
        FTMA_i = 10^(K_i/20) * Gbase;
        MF_i   = feedback(FTMA_i, 1, -1);
        if ~isstable(MF_i), continue; end

        S = allmargin(FTMA_i);
        if isempty(S.PhaseMargin), continue; end
        if isempty(S.GainMargin), GM_i = Inf; else, GM_i = 20 * log10(min(S.GainMargin)); end
        PM_i   = min(S.PhaseMargin);
        fc_max = max(S.PMFrequency) / (2*pi);  % Verifica TODOS os cruzamentos de 0 dB!

        if (GM_i < GM_min_dB) || (PM_i < PM_min_deg) || (fc_max > fc_max_Hz)
            continue;
        end

        [y_i, t_i] = step(MF_i, t_eval);
        info_i = stepinfo(y_i, t_i, 1.0, 'SettlingTimeThreshold', 0.02);
        if info_i.Overshoot > Mp_max_pct, continue; end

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
    error('Nenhum ME_PI atendeu GM >= %.1f dB, PM >= %.1f°, Mp <= %.1f%% e fc <= %.0f Hz!', ...
          GM_min_dB, PM_min_deg, Mp_max_pct, fc_max_Hz);
end

%% ========================================================================
%  4. RECONSTRUÇÃO E RELATÓRIO DO VENCEDOR ME_PI
%  ========================================================================
fz_e   = melhor.fz_Hz;
wz_e   = 2 * pi * fz_e;
K_dB_e = melhor.K_dB;
Kp_e   = 10^(K_dB_e / 20);
Ki_e   = Kp_e * wz_e;

Gc_e      = Kp_e * (s + wz_e) / s;
FTMA_best = Gc_e * G_ext;
MF_best   = feedback(FTMA_best, 1, -1);

S_best = allmargin(FTMA_best);
[GM_best, f_cg_b, PM_best, fc_e] = extrair_margens(S_best);
ess_best   = abs(1 - dcgain(MF_best)) * 100;
[y_b, t_b] = step(MF_best, t_eval);
info_best  = stepinfo(y_b, t_b, 1.0, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO AUTOMÁTICO — VENCEDOR ME_PI (PIOR CASO CCM, MI_PI FECHADA)\n');
fprintf('=========================================================================\n');
fprintf('  MI_PI Usado     : Kp_i = %.6f | Ki_i = %.4f (fc_i = %.0f Hz)\n', Kp_i, Ki_i, fc_i_ref);
fprintf('  Critérios ME    : GM >= %.1f dB | PM >= %.1f° | Mp <= %.1f%% | fc <= %.0f Hz\n', ...
        GM_min_dB, PM_min_deg, Mp_max_pct, fc_max_Hz);
fprintf('  Candidatos OK   : %d combinações válidas\n', total_ok);
fprintf('  Melhor ME_PI    : fz_e = %.1f Hz | K_dB = %.2f dB\n', fz_e, K_dB_e);
fprintf('  Forma Paralela  : Kp_e = %.6f A/V | Ki_e = %.4f A/(V.s)\n', Kp_e, Ki_e);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.2f Hz)\n', PM_best, fc_e);
fprintf('  Desacoplamento  : fc_i / fc_e = %.1fx\n', fc_i_ref / fc_e);
fprintf('  Erro Estac.     : ess  = %.2f%%\n', ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);
fprintf('=========================================================================\n');

%% ========================================================================
%  5. FIGURAS INTERATIVAS (BODE + STEP)
%  ========================================================================
pasta = fullfile(pwd, 'Figuras_ME_PI');
if salvarPNG && ~exist(pasta, 'dir'), mkdir(pasta); end

options = bodeoptions;
options.FreqUnits = 'Hz'; options.PhaseMatching = 'on'; options.Grid = 'on';
options.XLim = {[f_min_Hz, f_max_Hz]};
options.Title.String = sprintf('Diagrama de Bode (ME) - Controlador PI (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'ME Controlador PI (Automatico) - Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA_best, options);
try showCharacteristic(h_bode, 'AllStabilityMargins'); catch, end
if salvarPNG
    salvar_figura_segura(fig1, fullfile(pasta, 'ME_PI_02_Automatico_Bode.png'));
end

opts_s = timeoptions;
opts_s.Grid = 'on'; opts_s.TimeUnits = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PI (fz = %.0f Hz | K = %.2f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                              fz_e, K_dB_e, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'ME Controlador PI (Automatico) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF_best, T_sim_ms*1e-3, opts_s);
try
    showCharacteristic(h_step, 'PeakResponse');
    showCharacteristic(h_step, 'SettlingTime');
    showCharacteristic(h_step, 'SteadyState');
catch
end
if salvarPNG
    salvar_figura_segura(fig2, fullfile(pasta, 'ME_PI_02_Automatico_Degrau.png'));
    fprintf('  [OK] Figuras salvas em: %s\n', pasta);
end

if salvarMAT
    arq_mat = fullfile(pwd, 'Vencedor_ME_PI.mat');
    save(arq_mat, 'Kp_e', 'Ki_e', 'fz_e', 'K_dB_e', 'Gc_e', 'fc_e', 'GM_best', 'PM_best', 'Kp_i', 'Ki_i');
    fprintf('  [OK] Vencedor ME_PI salvo em: %s\n', arq_mat);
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
