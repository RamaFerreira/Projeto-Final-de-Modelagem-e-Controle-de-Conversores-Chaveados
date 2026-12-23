% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : ME_PID_01___Manual_Tentativa_e_Erro.m
% Objetivo   : Projeto MANUAL do Controlador PID + Polo na Malha Externa de
%              Tensão FV sobre G_ext(s) (MI_PI fechada) no PIOR CASO CCM.
%              Gera 2 figuras interativas (bodeplot + stepplot).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
% --- 1.1 AJUSTE MANUAL DO CONTROLADOR PID + POLO (ME) ---
%  NOTA FÍSICA: Como G_ext(s) tem pico estreito de +28,74 dB em ~1125 Hz,
%  o ganho de alta frequência K_dB deve ficar abaixo de -29 dB. Mesmo com
%  4 parâmetros, o PID NÃO supera o PI puro (~14 ms) na malha externa:
%    fz=150 Hz | zeta_z=1.00 | fp=250 Hz | K=-33 dB -> GM ≈ 48,5 dB | PM ≈ 73,8° | Ts ≈ 16,4 ms
fz_Hz  = 150.0;         % Frequência natural dos 2 zeros [Hz]
zeta_z =   1.00;        % Amortecimento dos zeros
fp_Hz  = 250.0;         % Frequência do polo de filtro [Hz]
K_dB   = -33.0;         % Ganho do PID+Polo em dB

% --- 1.2 MALHA INTERNA FECHADA (MI_PI ROBUSTO) ---
Kp_i = 0.063589;        % [1/A]
Ki_i = 86.6971;         % [1/(A.s)]

% --- 1.3 PIOR CASO CCM DA MALHA EXTERNA (Gvpvd) ---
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
salvarPNG = true;       % true = salva em Figuras_ME_PID/

%% ========================================================================
%  2. PLANTA EQUIVALENTE VISTA PELA MALHA EXTERNA (COM MI_PI FECHADA)
%  ========================================================================
G_ext = planta_externa_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, fs, Kp_i, Ki_i);

%% ========================================================================
%  3. CONTROLADOR PID + POLO (ME), FTMA E MALHA FECHADA (MF)
%  ========================================================================
s    = tf('s');
wz   = 2 * pi * fz_Hz;
wp   = 2 * pi * fp_Hz;
Klin = 10^(K_dB / 20);

Gc_e = Klin * (s^2 + 2*zeta_z*wz*s + wz^2) / (s * (s + wp));
FTMA = Gc_e * G_ext;
MF   = feedback(FTMA, 1, -1);

estavel = isstable(MF);
S       = allmargin(FTMA);
[GM_dB, f_cg, PM_deg, f_cf] = extrair_margens(S);

fprintf('=========================================================================\n');
fprintf('  MALHA EXTERNA — CONTROLADOR PID (MANUAL) — PIOR CASO CCM (MI FECHADA)\n');
fprintf('=========================================================================\n');
fprintf('  Parâmetros      : fz = %.1f Hz | zeta = %.2f | fp = %.0f Hz | K = %.2f dB\n', ...
        fz_Hz, zeta_z, fp_Hz, K_dB);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_dB, f_cg);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.1f Hz)\n', PM_deg, f_cf);
if estavel
    ess  = abs(1 - dcgain(MF)) * 100;
    info = stepinfo(MF, 'SettlingTimeThreshold', 0.02);
    fprintf('  Status Malha    : ESTÁVEL\n');
    fprintf('  Erro Estac.     : ess  = %.2f%%\n', ess);
    fprintf('  Sobressinal     : Mp   = %.2f%%\n', info.Overshoot);
    fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info.SettlingTime*1e3);
else
    fprintf('  Status Malha    : INSTÁVEL!\n');
end
fprintf('=========================================================================\n');

%% ========================================================================
%  4. FIGURAS INTERATIVAS (BODE + STEP)
%  ========================================================================
pasta = fullfile(pwd, 'Figuras_ME_PID');
if salvarPNG && ~exist(pasta, 'dir'), mkdir(pasta); end

options = bodeoptions;
options.FreqUnits = 'Hz'; options.PhaseMatching = 'on'; options.Grid = 'on';
options.XLim = {[f_min_Hz, f_max_Hz]};
options.Title.String = sprintf('Diagrama de Bode (ME) - Controlador PID (%s)', montar_str_margens(S));

fig1 = figure('Name', 'ME Controlador PID (Manual) - Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA, options);
try showCharacteristic(h_bode, 'AllStabilityMargins'); catch, end
if salvarPNG
    salvar_figura_segura(fig1, fullfile(pasta, 'ME_PID_01_Manual_Bode.png'));
end

opts_s = timeoptions;
opts_s.Grid = 'on'; opts_s.TimeUnits = 'milliseconds';
if estavel
    opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PID (fz = %.0f Hz | \\zeta = %.2f | fp = %.0f Hz | K = %.1f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                                  fz_Hz, zeta_z, fp_Hz, K_dB, ess, info.Overshoot, info.SettlingTime*1e3);
else
    opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PID (K = %.2f dB | INSTÁVEL!)', K_dB);
end

fig2 = figure('Name', 'ME Controlador PID (Manual) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF, T_sim_ms*1e-3, opts_s);
if estavel
    try
        showCharacteristic(h_step, 'PeakResponse');
        showCharacteristic(h_step, 'SettlingTime');
        showCharacteristic(h_step, 'SteadyState');
    catch
    end
end
if salvarPNG
    salvar_figura_segura(fig2, fullfile(pasta, 'ME_PID_01_Manual_Degrau.png'));
    fprintf('  [OK] Figuras salvas em: %s\n', pasta);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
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
