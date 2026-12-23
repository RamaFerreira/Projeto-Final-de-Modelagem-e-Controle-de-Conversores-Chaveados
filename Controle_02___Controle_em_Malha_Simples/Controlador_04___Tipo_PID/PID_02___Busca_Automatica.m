% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : PID_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA do melhor Controlador PID + Polo (causal)
%              em Malha Simples sobre -Gvpvd(s) no PIOR CASO CCM da Malha
%              Externa, seguindo os 4 portões (Estável, GM, PM, Mp -> menor Ts).
%              Gera APENAS 2 figuras interativas (bodeplot + stepplot):
%                Fig. 1 -> Diagrama de Bode (ME) com todas as margens
%                Fig. 2 -> Degrau Unitário (ME) em Malha Fechada
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
% --- 1.1 FAIXA DE BUSCA COM ZOOM (MÍNIMO : PASSO : MÁXIMO) ---
%  Nota: 1ª ressonância do Pior Caso CCM está em 393,9 Hz!
%  Como usar: rode uma vez -> veja onde caiu o ótimo -> feche [min, max]
%             e reduza o passo para dar "zoom" fino no ponto ótimo!

% Frequência dos 2 zeros fz [Hz]
fz_min    =  350;   fz_passo    =  100;   fz_max    =  650;

% Frequência do polo de filtro fp [Hz] (valores >= 800 Hz preservam fase!)
fp_min    =  800;   fp_passo    = 400;   fp_max    = 2800;

% Amortecimento dos zeros zeta_z (< 1 = complexos | 1.00 = reais)
zeta_min  = 0.05;   zeta_passo  = 0.05;  zeta_max  = 1;

% Folga extra de ganho K abaixo do teto (K_crit - GM_min) [dB]
folga_min =  0.0;   folga_passo = 1.0;   folga_max =  4.0;

% Montagem automática dos vetores
fz_vec    = fz_min    : fz_passo    : fz_max;
fp_vec    = fp_min    : fp_passo    : fp_max;
zeta_vec  = zeta_min  : zeta_passo  : zeta_max;
folgas_dB = folga_min : folga_passo : folga_max;

% --- 1.3 CRITÉRIOS DE PROJETO (HIERARQUIA DOS 4 PORTÕES) ---
GM_min_dB  =  6.0;      % Margem de Ganho mínima [dB] (10 dB = robusto; 6 dB = mais rápido)
PM_min_deg = 60.0;      % Margem de Fase mínima [graus] (padrão >= 60°)
Mp_max_pct =  2.0;      % Sobressinal máximo aceitável [%]

% --- 1.4 PARÂMETROS DA PLANTA NO PIOR CASO CCM DA MALHA EXTERNA (Gvpvd) ---
L12    = 612e-6;        % Indutor L1 = L2 (-10%) [H]
L3     = 4.23e-3;       % Indutor L3 (-10%) [H]
C1     = 4.23e-6;       % Capacitor C1 (-10%) [F]
CPV    = 517e-6;        % Capacitor de entrada C_PV (+10%) [F]
r_pv   = 6.320;         % Resistência dinâmica FV (mín. irradiância) [Ohm]
D1     = 0.9000;        % Razão cíclica máxima MPPT (Vpv = 22,1 V, RHPZ) [-]
Vo     = 400.0;         % Barramento CC regulado pelo inversor [V]
R_load = 0.10;          % Resistência de desacoplamento do barramento [Ohm]
fs     = 50e3;          % Frequência de chaveamento [Hz]

% --- 1.5 CONFIGURAÇÕES DE SIMULAÇÃO E EXPORTAÇÃO ---
T_sim_ms  = 60;         % Tempo da simulação do degrau [ms]
f_min_Hz  = 1;          % Frequência inicial do Bode [Hz]
f_max_Hz  = 50e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva as 2 figuras em Figuras_PID/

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
s       = tf('s');

%% ========================================================================
%  3. BUSCA AUTOMÁTICA EM (fz, fp, zeta_z, K_dB) — RÁPIDA E EXATA
%  ========================================================================
melhor.Ts_ms = Inf;
melhor.achou = false;
total_ok     = 0;
n_formas     = length(fz_vec) * length(fp_vec) * length(zeta_vec);
n_total      = n_formas * length(folgas_dB);

fprintf('Buscando o melhor PID + Polo (%d formatos x %d folgas = %d controladores)...\n', ...
        n_formas, length(folgas_dB), n_total);
fprintf('  fz    : %.1f : %.1f : %.1f Hz (%d pts)\n', fz_min, fz_passo, fz_max, length(fz_vec));
fprintf('  fp    : %.1f : %.1f : %.1f Hz (%d pts)\n', fp_min, fp_passo, fp_max, length(fp_vec));
fprintf('  zeta  : %.2f : %.2f : %.2f     (%d pts)\n', zeta_min, zeta_passo, zeta_max, length(zeta_vec));
fprintf('  folga : %.1f : %.1f : %.1f dB (%d pts)\n', folga_min, folga_passo, folga_max, length(folgas_dB));

for j = 1:length(fz_vec)
    fz_j = fz_vec(j);
    wz_j = 2 * pi * fz_j;

    for m = 1:length(fp_vec)
        fp_m = fp_vec(m);
        wp_m = 2 * pi * fp_m;

        for q = 1:length(zeta_vec)
            zz_q  = zeta_vec(q);
            Gbase = ((s^2 + 2*zz_q*wz_j*s + wz_j^2) / (s * (s + wp_m))) * Gplanta;

            % Descobre o ganho crítico K_crit_dB diretamente via allmargin
            S0 = allmargin(Gbase);
            if isempty(S0.GainMargin)
                continue;
            end
            K_crit_dB = 20 * log10(min(S0.GainMargin));

            for f_idx = 1:length(folgas_dB)
                K_i    = K_crit_dB - GM_min_dB - folgas_dB(f_idx);
                Klin_i = 10^(K_i / 20);
                FTMA_i = Klin_i * Gbase;
                MF_i   = feedback(FTMA_i, 1, -1);

                if ~isstable(MF_i)
                    continue;
                end

                S = allmargin(FTMA_i);
                if isempty(S.GainMargin) || isempty(S.PhaseMargin)
                    continue;
                end
                GM_i = 20 * log10(min(S.GainMargin));
                PM_i = min(S.PhaseMargin);

                if (GM_i < GM_min_dB - 1e-3) || (PM_i < PM_min_deg)
                    continue;
                end

                info_i = stepinfo(MF_i, 'SettlingTimeThreshold', 0.02);
                Mp_i   = info_i.Overshoot;
                Ts_i   = info_i.SettlingTime * 1e3;

                if Mp_i > Mp_max_pct
                    continue;
                end

                total_ok = total_ok + 1;

                % Como todos têm ess = 0% e passam em GM, PM e Mp, vence o menor Ts!
                if Ts_i < melhor.Ts_ms
                    melhor.achou  = true;
                    melhor.fz_Hz  = fz_j;
                    melhor.fp_Hz  = fp_m;
                    melhor.zeta_z = zz_q;
                    melhor.folga  = folgas_dB(f_idx);
                    melhor.K_dB   = K_i;
                    melhor.Ts_ms  = Ts_i;
                end
            end
        end
    end
end

if ~melhor.achou
    error(['Nenhum PID + Polo atendeu GM >= %.1f dB, PM >= %.1f° e Mp <= %.1f%%. ' ...
           'Relaxe algum critério ou amplie a grade de fz_vec/fp_vec.'], ...
           GM_min_dB, PM_min_deg, Mp_max_pct);
end

%% ========================================================================
%  4. RECONSTRUÇÃO E RELATÓRIO DO MELHOR PID + POLO ENCONTRADO
%  ========================================================================
fz_best   = melhor.fz_Hz;
fp_best   = melhor.fp_Hz;
zz_best   = melhor.zeta_z;
K_best_dB = melhor.K_dB;

wz_best   = 2 * pi * fz_best;
wp_best   = 2 * pi * fp_best;
Klin_best = 10^(K_best_dB / 20);

Gc_best   = Klin_best * (s^2 + 2*zz_best*wz_best*s + wz_best^2) / (s * (s + wp_best));
FTMA_best = Gc_best * Gplanta;
MF_best   = feedback(FTMA_best, 1, -1);

S_best = allmargin(FTMA_best);
[gm_b, ig]    = min(S_best.GainMargin);  GM_best = 20*log10(gm_b); f_cg_b = S_best.GMFrequency(ig)/(2*pi);
[PM_best, ip] = min(S_best.PhaseMargin); f_cf_b  = S_best.PMFrequency(ip)/(2*pi);

y_ss_best = dcgain(MF_best);
ess_best  = abs(1 - y_ss_best) * 100;
info_best = stepinfo(MF_best, 'SettlingTimeThreshold', 0.02);

% Ganhos equivalentes na forma PID + Filtro Global: (Kp + Ki/s + Kd*s) * wp/(s + wp)
Kp_best = Klin_best * 2 * zz_best * wz_best / wp_best;
Ki_best = Klin_best * wz_best^2 / wp_best;
Kd_best = Klin_best / wp_best;

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO DA BUSCA AUTOMÁTICA — MELHOR PID + POLO (PIOR CASO CCM)\n');
fprintf('=========================================================================\n');
fprintf('  Critérios       : GM >= %.1f dB | PM >= %.1f° | Mp <= %.1f%% | Menor Ts\n', ...
        GM_min_dB, PM_min_deg, Mp_max_pct);
fprintf('  Candidatos OK   : %d de %d controladores válidos\n', total_ok, n_total);
fprintf('  Melhor PID+Polo : fz = %.1f Hz | zeta_z = %.2f | fp = %.1f Hz | K = %.2f dB (folga %.1f dB)\n', ...
        fz_best, zz_best, fp_best, K_best_dB, melhor.folga);
fprintf('  Forma PID+Filtro: Kp = %.6f | Ki = %.4f | Kd = %.2e | fp = %.0f Hz\n', ...
        Kp_best, Ki_best, Kd_best, fp_best);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.2f Hz)\n', PM_best, f_cf_b);
fprintf('  Valor Final     : y_ss = %.4f  (Erro estacionário ess = %.2f%%)\n', y_ss_best, ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);
fprintf('  Undershoot      : %.2f%%\n', info_best.Undershoot);
fprintf('-------------------------------------------------------------------------\n');
avisos = 0;
if fz_best <= fz_vec(1) && length(fz_vec) > 1,    fprintf('  [ZOOM] fz bateu no MÍNIMO (%.1f Hz) -> tente reduzir fz_min!\n', fz_best); avisos = avisos+1; end
if fz_best >= fz_vec(end) && length(fz_vec) > 1,  fprintf('  [ZOOM] fz bateu no MÁXIMO (%.1f Hz) -> tente aumentar fz_max!\n', fz_best); avisos = avisos+1; end
if fp_best <= fp_vec(1) && length(fp_vec) > 1,    fprintf('  [ZOOM] fp bateu no MÍNIMO (%.1f Hz) -> tente reduzir fp_min!\n', fp_best); avisos = avisos+1; end
if fp_best >= fp_vec(end) && length(fp_vec) > 1,  fprintf('  [ZOOM] fp bateu no MÁXIMO (%.1f Hz) -> tente aumentar fp_max!\n', fp_best); avisos = avisos+1; end
if zz_best <= zeta_vec(1) && length(zeta_vec) > 1,fprintf('  [ZOOM] zeta bateu no MÍNIMO (%.2f)  -> tente reduzir zeta_min!\n', zz_best); avisos = avisos+1; end
if zz_best >= zeta_vec(end) && length(zeta_vec) > 1,fprintf('  [ZOOM] zeta bateu no MÁXIMO (%.2f)  -> tente aumentar zeta_max!\n', zz_best); avisos = avisos+1; end
if avisos == 0
    fprintf('  [OK] Ótimo caiu no INTERIOR da faixa! Para refinar, feche [min, max] e diminua o passo.\n');
end
fprintf('=========================================================================\n');

%% ========================================================================
%  5. FIGURA 1 DE 2: DIAGRAMA DE BODE DA FTMA COM MARGENS
%  ========================================================================
options = bodeoptions;
options.FreqUnits     = 'Hz';
options.PhaseMatching = 'on';
options.Grid          = 'on';
options.XLim          = {[f_min_Hz, f_max_Hz]};
options.Title.String  = sprintf('Diagrama de Bode (ME) - Controlador PID (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'Controlador PID+Polo (Automatico) - Diagrama de Bode (FTMA)', ...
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
opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PID (fz = %.0f Hz | \\zeta = %.2f | fp = %.0f Hz | K = %.1f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                              fz_best, zz_best, fp_best, K_best_dB, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'Controlador PID+Polo (Automatico) - Degrau Unitario (MF)', ...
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
    pasta = fullfile(pwd, 'Figuras_PID');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, fullfile(pasta, 'PID_02_Automatico_Bode.png'),   'Resolution', 300);
    exportgraphics(fig2, fullfile(pasta, 'PID_02_Automatico_Degrau.png'), 'Resolution', 300);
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
