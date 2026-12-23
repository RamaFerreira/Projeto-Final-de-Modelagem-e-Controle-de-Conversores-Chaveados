function Core_05___Resumo(Tabela_Rank, FT)
% =========================================================================
% CORE_05___RESUMO - Exibe no Command Window um resumo limpo e direto do
%                    ÚNICO PIOR CASO em CCM vs. MELHOR CASO encontrado.
% =========================================================================
    n     = height(Tabela_Rank);
    pior  = Tabela_Rank(1, :);
    melh  = Tabela_Rank(end, :);
    n_ccm = sum(Tabela_Rank.CCM_ok);

    fprintf('\n=========================================================================\n');
    fprintf('  RESULTADO DA VARIAÇÃO PARAMÉTRICA (%s) — HIERARQUIA DO PROFESSOR\n', upper(FT));
    fprintf('  1º Mais próximo do eixo jw | 2º Mais afastado do eixo real (oscilatório)\n');
    fprintf('  Casos válidos analisados: %d  |  Em CCM: %d/%d (%.1f%%)\n', ...
            n, n_ccm, n, 100*n_ccm/n);
    fprintf('=========================================================================\n');

    fprintf('  [ÚNICO PIOR CASO #1 — VERMELHO INTENSO]\n');
    fprintf('    Armazenadores : L1=L2 = %.0f µH | L3 = %.2f mH | C1 = %.2f µF | C2 = %.1f µF\n', ...
            pior.L1*1e6, pior.L3*1e3, pior.C1*1e6, pior.C2*1e6);
    fprintf('    Operação      : R = %.1f Ω | D = %.4f | Vg = %.1f V | CCM = %d\n', ...
            pior.R, pior.D1, pior.Vg, pior.CCM_ok);
    fprintf('    Dinâmica      : σ_crit = %.2f rad/s (Ts ≈ %.1f ms)\n', ...
            pior.Max_Re_Polo, pior.Ts_est_ms);
    fprintf('    Ressonâncias  : fn1 = %.1f Hz (ζ1 = %.4f) | fn2 = %.1f Hz (ζ2 = %.4f)\n', ...
            pior.fn1_Hz, pior.zeta1, pior.fn2_Hz, pior.zeta2);
    if isfinite(pior.fz_RHP_Hz)
        fprintf('    Zeros RHPZ    : fz_RHP = %.1f Hz (Re = +%.1f rad/s) | Kdc = %.1f\n', ...
                pior.fz_RHP_Hz, pior.Re_RHP, pior.Kdc);
    else
        fprintf('    Zeros (Notch) : Re(z) = 0 rad/s (eixo jw) | Kdc = %.4f\n', pior.Kdc);
    end

    fprintf('-------------------------------------------------------------------------\n');
    fprintf('  [MELHOR CASO #%d — AZUL ESCURO]\n', n);
    fprintf('    Armazenadores : L1=L2 = %.0f µH | L3 = %.2f mH | C1 = %.2f µF | C2 = %.1f µF\n', ...
            melh.L1*1e6, melh.L3*1e3, melh.C1*1e6, melh.C2*1e6);
    fprintf('    Operação      : R = %.1f Ω | D = %.4f | Vg = %.1f V | CCM = %d\n', ...
            melh.R, melh.D1, melh.Vg, melh.CCM_ok);
    fprintf('    Dinâmica      : σ_crit = %.2f rad/s (Ts ≈ %.1f ms)\n', ...
            melh.Max_Re_Polo, melh.Ts_est_ms);
    fprintf('    Ressonâncias  : fn1 = %.1f Hz (ζ1 = %.4f) | fn2 = %.1f Hz (ζ2 = %.4f)\n', ...
            melh.fn1_Hz, melh.zeta1, melh.fn2_Hz, melh.zeta2);
    fprintf('=========================================================================\n\n');
end
