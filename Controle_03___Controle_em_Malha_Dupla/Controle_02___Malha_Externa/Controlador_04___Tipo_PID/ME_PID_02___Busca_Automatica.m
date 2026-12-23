% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : ME_PID_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA em grade (min : passo : max) do melhor
%              Controlador PID + Polo na Malha Externa de Tensão FV com
%              MI_PI Robusto fechado (lido de Vencedor_MI_PI.mat), cumprindo
%              os 4 portões: GM >= 6 dB, PM >= 60°, Mp <= 2%, fc <= 150 Hz.
%              Exibe alertas [ZOOM] nas bordas e converte p/ (Kp, Ki, Kd).
%              Gera 2 figuras interativas (bodeplot + stepplot).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI: MIN : PASSO : MAX]
%  ========================================================================
% --- 1.1 Frequência dos 2 zeros fz_e [Hz] ---
fz_min_Hz    =  30.0;
fz_passo_Hz  =  30.0;
fz_max_Hz    = 180.0;

% --- 1.2 Frequência do polo de filtro derivativo fp_e [Hz] ---
fp_min_Hz    =  200.0;
fp_passo_Hz  =  250.0;
fp_max_Hz    = 1200.0;

% --- 1.3 Amortecimento dos zeros zeta [-] ---
zeta_min     = 0.40;
zeta_passo   = 0.20;
zeta_max     = 1.00;

% --- 1.4 Faixa de ganho K_dB [dB] ---
K_min_dB     = -44.0;
K_passo_dB   =   1.0;
K_max_dB     = -24.0;

% --- 1.5 Critérios de Projeto da Malha Externa (4 Portões) ---
GM_min_dB  =   6.0;     % Margem de Ganho mínima [dB]
PM_min_deg =  60.0;     % Margem de Fase mínima [graus]
Mp_max_pct =   2.0;     % Sobressinal máximo [%]

% --- Carrega automaticamente o Vencedor MI_PI (ou usa fallback idêntico) ---
[Kp_i, Ki_i, fc_i_ref] = carregar_vencedor_MI_PI();
fc_max_Hz  = fc_i_ref / 10;  % Desacoplamento clássico >= 10x (1 década abaixo de fc_i)

% --- 1.6 Pior Caso CCM da Malha Externa (Gvpvd) ---
L12    = 612e-6;        % [H] (-10%)
L3     = 4.23e-3;       % [H] (-10%)
C1     = 4.23e-6;       % [F] (-10%)
CPV    = 517e-6;        % [F] (+10%)
r_pv   = 6.320;         % [Ohm]
D1     = 0.9000;        % [-]
Vo     = 400.0;         % [V]
R_load = 0.10;          % [Ohm]
fs     = 50e3;          % [Hz]

% --- 1.7 Visualização e Exportação ---
T_sim_ms  = 50;         % Janela do degrau [ms]
f_min_Hz  = 1;          % Frequência inicial do Bode [Hz]
f_max_Hz  = 10e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva em Figuras_ME_PID/

%% ========================================================================
%  2. PLANTA EQUIVALENTE VISTA PELA MALHA EXTERNA (COM MI_PI FECHADA)
%  ========================================================================
G_ext = planta_externa_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, fs, Kp_i, Ki_i);
s     = tf('s');

%% ========================================================================
%  3. BUSCA AUTOMÁTICA EM GRADE (fz, fp, zeta, K_dB)
%  ========================================================================
fz_vec   = fz_min_Hz  : fz_passo_Hz  : fz_max_Hz;
fp_vec   = fp_min_Hz  : fp_passo_Hz  : fp_max_Hz;
zeta_vec = zeta_min   : zeta_passo   : zeta_max;
K_vec    = K_min_dB   : K_passo_dB   : K_max_dB;
t_eval   = linspace(0, 0.20, 3000);

n_formas = numel(fz_vec) * numel(fp_vec) * numel(zeta_vec);
n_total  = n_formas * numel(K_vec);

fprintf('Buscando o melhor ME_PID (%d formatos x %d ganhos = %d controladores)...\n', ...
        n_formas, numel(K_vec), n_total);
fprintf('  fz   : %.1f : %.1f : %.1f Hz (%d pts)\n', fz_min_Hz, fz_passo_Hz, fz_max_Hz, numel(fz_vec));
fprintf('  fp   : %.1f : %.1f : %.1f Hz (%d pts)\n', fp_min_Hz, fp_passo_Hz, fp_max_Hz, numel(fp_vec));
fprintf('  zeta : %.2f : %.2f : %.2f     (%d pts)\n', zeta_min, zeta_passo, zeta_max, numel(zeta_vec));
fprintf('  K_dB : %.1f : %.1f : %.1f dB (%d pts)\n', K_min_dB, K_passo_dB, K_max_dB, numel(K_vec));

melhor.Ts_ms = Inf;
melhor.achou = false;
total_ok     = 0;

for j = 1:numel(fz_vec)
    fz_j = fz_vec(j); wz_j = 2*pi*fz_j;
    for m = 1:numel(fp_vec)
        fp_m = fp_vec(m); wp_m = 2*pi*fp_m;
        for q = 1:numel(zeta_vec)
            zz_q  = zeta_vec(q);
            Gbase = ((s^2 + 2*zz_q*wz_j*s + wz_j^2) / (s * (s + wp_m))) * G_ext;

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
                    melhor.achou  = true;
                    melhor.fz_Hz  = fz_j;
                    melhor.fp_Hz  = fp_m;
                    melhor.zeta_z = zz_q;
                    melhor.K_dB   = K_i;
                    melhor.Ts_ms  = Ts_i;
                end
            end
        end
    end
end

if ~melhor.achou
    error('Nenhum ME_PID atendeu GM >= %.1f dB, PM >= %.1f°, Mp <= %.1f%% e fc <= %.0f Hz!', ...
          GM_min_dB, PM_min_deg, Mp_max_pct, fc_max_Hz);
end

%% ========================================================================
%  4. RECONSTRUÇÃO, CONVERSÃO (Kp, Ki, Kd) E ALERTAS [ZOOM]
%  ========================================================================
fz_b = melhor.fz_Hz; fp_b = melhor.fp_Hz; zz_b = melhor.zeta_z; K_b = melhor.K_dB;
wz_b = 2*pi*fz_b;    wp_b = 2*pi*fp_b;
Klin = 10^(K_b / 20);

Gc_b      = Klin * (s^2 + 2*zz_b*wz_b*s + wz_b^2) / (s * (s + wp_b));
FTMA_best = Gc_b * G_ext;
MF_best   = feedback(FTMA_best, 1, -1);

% Conversão para forma PID + Filtro (Kp + Ki/s + Kd*s) / (1 + s/wp)
Ki_pid = Klin * (wz_b^2) / wp_b;
Kp_pid = (2 * zz_b * wz_b * Klin) / wp_b;
Kd_pid = Klin / wp_b;

S_best = allmargin(FTMA_best);
[GM_best, f_cg_b, PM_best, f_cf_b] = extrair_margens(S_best);
ess_best   = abs(1 - dcgain(MF_best)) * 100;
[y_b, t_b] = step(MF_best, t_eval);
info_best  = stepinfo(y_b, t_b, 1.0, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO AUTOMÁTICO — MELHOR ME_PID (PIOR CASO CCM, MI_PI FECHADA)\n');
fprintf('=========================================================================\n');
fprintf('  MI_PI Usado     : Kp_i = %.6f | Ki_i = %.4f (fc_i = %.0f Hz)\n', Kp_i, Ki_i, fc_i_ref);
fprintf('  Critérios ME    : GM >= %.1f dB | PM >= %.1f° | Mp <= %.1f%% | fc <= %.0f Hz\n', ...
        GM_min_dB, PM_min_deg, Mp_max_pct, fc_max_Hz);
fprintf('  Candidatos OK   : %d de %d controladores válidos\n', total_ok, n_total);
fprintf('  Melhor ME_PID   : fz = %.1f Hz | zeta = %.2f | fp = %.0f Hz | K = %.2f dB\n', ...
        fz_b, zz_b, fp_b, K_b);
fprintf('  Forma PID+Filtro: Kp = %.6f | Ki = %.4f | Kd = %.2e | fp = %.0f Hz\n', ...
        Kp_pid, Ki_pid, Kd_pid, fp_b);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.2f Hz)\n', PM_best, f_cf_b);
fprintf('  Desacoplamento  : fc_i / fc_e = %.1fx\n', fc_i_ref / f_cf_b);
fprintf('  Erro Estac.     : ess  = %.2f%%\n', ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);

alerta = false;
if numel(fz_vec) > 1 && abs(fz_b - fz_vec(1)) < 1e-6
    fprintf('  [ZOOM] fz bateu no MÍNIMO (%.1f Hz) -> tente reduzir fz_min_Hz!\n', fz_b); alerta = true;
elseif numel(fz_vec) > 1 && abs(fz_b - fz_vec(end)) < 1e-6
    fprintf('  [ZOOM] fz bateu no MÁXIMO (%.1f Hz) -> tente aumentar fz_max_Hz!\n', fz_b); alerta = true;
end
if numel(fp_vec) > 1 && abs(fp_b - fp_vec(1)) < 1e-6
    fprintf('  [ZOOM] fp bateu no MÍNIMO (%.0f Hz) -> tente reduzir fp_min_Hz!\n', fp_b); alerta = true;
elseif numel(fp_vec) > 1 && abs(fp_b - fp_vec(end)) < 1e-6
    fprintf('  [ZOOM] fp bateu no MÁXIMO (%.0f Hz) -> tente aumentar fp_max_Hz!\n', fp_b); alerta = true;
end
if numel(zeta_vec) > 1 && abs(zz_b - zeta_vec(1)) < 1e-6
    fprintf('  [ZOOM] zeta bateu no MÍNIMO (%.2f) -> tente reduzir zeta_min!\n', zz_b); alerta = true;
elseif numel(zeta_vec) > 1 && abs(zz_b - zeta_vec(end)) < 1e-6
    fprintf('  [ZOOM] zeta bateu no MÁXIMO (%.2f) -> tente aumentar zeta_max!\n', zz_b); alerta = true;
end
if numel(K_vec) > 1 && abs(K_b - K_vec(1)) < 1e-6
    fprintf('  [ZOOM] K_dB bateu no MÍNIMO (%.1f dB) -> tente reduzir K_min_dB!\n', K_b); alerta = true;
elseif numel(K_vec) > 1 && abs(K_b - K_vec(end)) < 1e-6
    fprintf('  [ZOOM] K_dB bateu no MÁXIMO (%.1f dB) -> tente aumentar K_max_dB!\n', K_b); alerta = true;
end
if ~alerta
    fprintf('  [OK] Todos os parâmetros ficaram no interior da grade (ótimo local fechado!)\n');
end
fprintf('=========================================================================\n');

%% ========================================================================
%  5. FIGURAS INTERATIVAS (BODE + STEP)
%  ========================================================================
pasta = fullfile(pwd, 'Figuras_ME_PID');
if salvarPNG && ~exist(pasta, 'dir'), mkdir(pasta); end

options = bodeoptions;
options.FreqUnits = 'Hz'; options.PhaseMatching = 'on'; options.Grid = 'on';
options.XLim = {[f_min_Hz, f_max_Hz]};
options.Title.String = sprintf('Diagrama de Bode (ME) - Controlador PID (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'ME Controlador PID (Automatico) - Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA_best, options);
try showCharacteristic(h_bode, 'AllStabilityMargins'); catch, end
if salvarPNG
    salvar_figura_segura(fig1, fullfile(pasta, 'ME_PID_02_Automatico_Bode.png'));
end

opts_s = timeoptions;
opts_s.Grid = 'on'; opts_s.TimeUnits = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PID (fz = %.0f Hz | \\zeta = %.2f | fp = %.0f Hz | K = %.1f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                              fz_b, zz_b, fp_b, K_b, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'ME Controlador PID (Automatico) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF_best, T_sim_ms*1e-3, opts_s);
try
    showCharacteristic(h_step, 'PeakResponse');
    showCharacteristic(h_step, 'SettlingTime');
    showCharacteristic(h_step, 'SteadyState');
catch
end
if salvarPNG
    salvar_figura_segura(fig2, fullfile(pasta, 'ME_PID_02_Automatico_Degrau.png'));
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
