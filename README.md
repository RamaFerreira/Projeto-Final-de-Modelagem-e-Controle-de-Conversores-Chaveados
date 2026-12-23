# Modelagem, Controle Digital e GMPPT do Conversor Boost Modificado VMC-LCD

**Universidade Federal de Pernambuco (UFPE)**  
**Programa de Pós-Graduação em Engenharia Elétrica (PPGEE)**  
**Disciplina:** Modelagem e Controle de Conversores Chaveados  
**Discente:** Ramatis Barros Madureira Ferreira  
**Docentes:** Prof. Dr. Fabrício Bradaschia e Prof. Dr. Leonardo Rodrigues Limongi

---

## Sobre o Projeto

Este repositório reúne todos os scripts **MATLAB (`.m`)**, dados linearizados (`.mat`) e modelos chaveados em **Simulink (`.slx` / `.mdl`)** desenvolvidos para a modelagem dinâmica por Espaço de Estados Médios (SSA), variação paramétrica em CCM, projeto automatizado de controladores digitais (Malha Simples e Malha Dupla) e integração com rastreador global de máxima potência (**GMPPT Segmental P&J**) aplicados ao conversor *Boost* não isolado com célula *Switched-Inductor* e célula multiplicadora de tensão (**VMC-LCD**) proposto por **Gholizadeh et al. (2025)**.

### Especificações Nominais (STC)
- **Módulo FV de referência:** Canadian Solar CS6W-550MS (*Half-Cell*, $550\text{ Wp}$, $V_{mp} = 41{,}7\text{ V}$, $I_{mp} = 13{,}20\text{ A}$, $r_{pv} = 3{,}16\;\Omega$, $I_N = 26{,}40\text{ A}$)
- **Canal MPPT de referência:** Microinversor NEP BDM-2000 (faixa MPPT $22\text{--}55\text{ V}$, limite $18\text{ A}$/canal, barramento CC $V_o = 400\text{ V}$)
- **Passivos e chaveamento ($f_s = 50\text{ kHz}$, $T_s = 20\;\mu\text{s}$, $t_d = 1{,}5\,T_s = 30\;\mu\text{s}$):**
  - $L_1 = L_2 = 680\;\mu\text{H}$ | $L_3 = 4{,}7\text{ mH}$ | $C_1 = 4{,}7\;\mu\text{F}$ (MKP) | $C_2 = 10\;\mu\text{F}$ (MKP) | $C_{PV} = 470\;\mu\text{F}$
  - Razão cíclica nominal: $D = 0{,}8248$ ($G_b = 9{,}593$) | Faixa MPPT em CCM: $D \in [0{,}779;\,0{,}900]$

---

## Estrutura do Repositório

| Pasta | Descrição | Principais Arquivos |
| :--- | :--- | :--- |
| **`Modelagem_01___Validacao_Inicial`** | Validação do ganho estático $G_b(D) = \frac{1+D^2}{1-D}$ na topologia original e na versão adaptada fotovoltaica. | `Boost_Modificado_VMC_LCD___Autor.slx`, `Boost_Modificado_VMC_LCD___Solar.slx`, `Validacao_01/02___Step_Unitario_*.m` |
| **`Modelagem_02___Validacao_FT1_Vpvd`** | Modelo SSA de 4ª ordem e validação experimental via *AC Sweep* ($10\text{ Hz} \to 10\text{ kHz}$, 100 pontos) de $G_{v_{pv}d}(s)$. | `Boost_Modificado_VMC_LCD___Modelagem_SSA.m`, `Boost_Modificado_VMC_LCD___AC_Sweep_TF1.m`, `Boost_Modificado_VMC_LCD___Modelagem_FT1.mdl` |
| **`Modelagem_03___Validacao_FT2_ViL12d`** | Modelo SSA de 4ª ordem e validação experimental via *AC Sweep* ($10\text{ Hz} \to 10\text{ kHz}$, 100 pontos) de $G_{i_{L12}d}(s)$. | `Boost_Modificado_VMC_LCD___Modelagem_SSA.m`, `Boost_Modificado_VMC_LCD___AC_Sweep_TF2.m`, `Boost_Modificado_VMC_LCD___Modelagem_FT2.mdl` |
| **`Modelagem_04___Variacao_Parametrica`** | Varredura simultânea de **15.625 combinações** em 100% CCM ($\pm 10\%$ nos passivos, $r_{pv}$ e faixa MPPT) para identificar os piores casos da ME ($D = 0{,}900$, RHPZ) e da MI ($D = 0{,}779$). | `VP_01___Simultanea_Todos_Parametros.m`, `Core_01` a `Core_05`, `Planta_Solar_Nominal_e_Pior_Caso*.mat` |
| **`Controle_01___FTMA`** | Análise em malha aberta (Step, Bode com margens e LGR) confrontando planta nominal versus piores casos CCM. | `FTMA_00___Planta_SSA.m`, `FTMA_01___Degrau_Step.m`, `FTMA_02___Bode_e_Margens.m`, `FTMA_03___LGR_rlocus.m` |
| **`Controle_02___Controle_em_Malha_Simples`** | Síntese automatizada (P, I, PI e **PID + Polo**) em Malha Simples com atraso digital ($1{,}5\,T_s$ via Padé) e validação Nominal vs. Pior Caso. | `P_02`, `I_02`, `PI_02`, `PID_02___Busca_Automatica.m`, `MS_05___Validacao_Final_PID_Nominal_vs_Pior.m` |
| **`Controle_03___Controle_em_Malha_Dupla`** | Síntese automatizada em cascata da Malha Interna (**MI-PI**) e Malha Externa (**ME-PI**), verificação do desacoplamento espectral ($369\times$) e validação nos 3 cenários. | `MI_*_02___Busca_Automatica.m`, `ME_*_02___Busca_Automatica.m`, `Val_01___Desacoplamento_MI_vs_ME.m`, `Val_02___Degrau_Unitario_Nominal_vs_Pior.m` |
| **`Controle_04___Validacao_do_Controlador`** | Simulações chaveadas completas em malha fechada (MS, MD e **MD + GMPPT Segmental P&J** com módulo *Half-Cell* real a $50\,^\circ\text{C}$ sob sombreamento de 1/6) e scripts de plotagem. | `Boost_Modificado_VMC_LCD___Controlado_MS.slx`, `..._Controlado_MD.slx`, `..._Controlado_MD_e_GMPPT.slx`, `Plot_01` a `Plot_04` |

---

## Síntese dos Resultados Chaveados (Simulink, $f_s = 50\text{ kHz}$)

| Arquitetura | Degrau / Cenário | $T_s$ / $T_{\text{track}}$ | $M_p$ / $\eta_{\text{GMPPT}}$ | $V_o$ (Desvio) | $I_{L1,\text{pico}}$ |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Malha Simples (PID + Polo)** | $30{,}7\text{ V} \to 41{,}7\text{ V}$ | $6{,}89\text{ ms}$ | $M_p = 0{,}76\%$ | $400{,}14\text{ V}$ ($0{,}03\%$) | $14{,}19\text{ A}$ *(sem proteção)* |
| **Malha Dupla (PI + PI)** | $30{,}7\text{ V} \to 41{,}7\text{ V}$ | $67{,}3\text{ ms}$ | $M_p = 0{,}09\%$ | $400{,}14\text{ V}$ ($0{,}03\%$) | **$7{,}42\text{ A}$ ($-47{,}7\%$)** |
| **MD + GMPPT (*Segmental P&J*)** | $T = 50\,^\circ\text{C}$, PSC $1/6$ ($1000 \to 600\text{ W/m}^2$) | **$37\text{ ms}$** | **$\eta = 99{,}9\%$** ($436{,}2\text{ W}$) | $400{,}11\text{ V}$ ($0{,}03\%$) | **$7{,}15\text{ A}$ (limite $9\text{ A}$)** |

---

## Referências Principais

- **Gholizadeh, H. et al.** *A Non-Isolated Extendable Boost Topology With Continuous Input and Output Currents*. IEEE Access, v. 13, p. 64948–64961, 2025. DOI: `10.1109/ACCESS.2025.3557897`.
- **Teng, J.-H.; Wu, H.-C.; Cheng, C.-W.** *Global Maximum Power Point Tracking for Photovoltaic Systems Under Partial Shading With Minimal Measurement Sets*. IEEE Transactions on Instrumentation and Measurement, v. 75, art. 9007812, 2026. DOI: `10.1109/TIM.2026.3720879`.
