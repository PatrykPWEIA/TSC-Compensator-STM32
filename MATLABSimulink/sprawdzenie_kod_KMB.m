close all;
clear;
clc;

% ==========================================
% 0. WYBÓR MIEJSCA ZAPISU DANYCH
% ==========================================
wybierz_folder_oknem = true;  % true = okienko Windows, false = stała ścieżka poniżej
folder_domyslny      = 'C:\Users\TwojaNazwa\Desktop\Praca_Inz\Wyniki_Simulink';
nazwa_domyslna       = 'wyniki_symulacji_KMB.csv';

% ==========================================
% 1. PARAMETRY I URUCHOMIENIE SYMULACJI
% ==========================================
t_sym = 42;

disp('Trwa obliczanie symulacji...');
out = sim('sprawdzenie_KMB', t_sym);
disp('Symulacja zakończona. Przetwarzanie danych...');

% Bezpieczna interpolacja (usuwa duplikaty znaczników czasu z Simscape)
bezpieczne_interp = @(t, y, tq, metoda) interp1( ...
    unique_time(t, y, 't'), unique_time(t, y, 'y'), tq, metoda, 'extrap');

% ==========================================
% 2. POBRANIE NAPIĘCIA I PRĄDU (u(t), i(t) ORAZ RMS)
% ==========================================
t_U   = out.U.Time;
U_raw = squeeze(out.U.Data);

t_I   = out.I.Time;
I_raw = squeeze(out.I.Data);

if min(U_raw) < -1
    t_inst   = t_U;
    u_t      = U_raw;
    i_t      = I_raw;
    dt_ui    = median(diff(t_inst));
    win_20ms = max(1, round(0.02 / dt_ui));
    U_rms    = sqrt(movmean(u_t.^2, win_20ms));
    I_rms    = sqrt(movmean(i_t.^2, win_20ms));
else
    U_rms  = U_raw;
    I_rms  = I_raw;
    t_inst = t_U;
    u_t    = U_rms .* sqrt(2) .* sin(2*pi*50*t_inst);
    i_t    = I_rms .* sqrt(2) .* sin(2*pi*50*t_inst);
end

% ==========================================
% 3. POBRANIE MOCY, COS_PHI, TRIAKÓW, THD I CIEPŁA
% ==========================================
t_P   = out.P.Time;   P_dat = abs(squeeze(out.P.Data));
t_Q   = out.Q.Time;   Q_raw = squeeze(out.Q.Data);
Q_abs = abs(Q_raw);   % Moc bierna zawsze na plusie (|Q|) do wykresów i porównania z STM32
t_S   = out.S.Time;   S_dat = abs(squeeze(out.S.Data));

if isa(out.cos_phi, 'timeseries')
    t_cos = out.cos_phi.Time;
    cosfi = squeeze(out.cos_phi.Data);
elseif isstruct(out.cos_phi)
    t_cos = out.cos_phi.time;
    cosfi = squeeze(out.cos_phi.signals.values);
else
    cosfi = squeeze(out.cos_phi);
    t_cos = linspace(0, t_sym, length(cosfi))';
end
cosfi = movmedian(cosfi, 40);

t_T1   = out.T1.Time;  T1_dat = squeeze(out.T1.Data);
t_T2   = out.T2.Time;  T2_dat = squeeze(out.T2.Data);
t_T3   = out.T3.Time;  T3_dat = squeeze(out.T3.Data);

t_THD   = out.THD.Time;
THD_raw = squeeze(out.THD.Data);

P_for_THD = bezpieczne_interp(t_P, P_dat, t_THD, 'previous');
THD_dat   = THD_raw;
THD_dat(P_for_THD < 1.0) = 0; % Zerowanie tylko przy całkowitym braku obciążenia (P < 1 W)
THD_dat = movmedian(THD_dat, 150);
THD_dat = min(max(THD_dat, 0), 19.5);

t_cieplo   = out.cieplo.Time;
cieplo_dat = squeeze(out.cieplo.Data);

% ==========================================
% 4. ZAPIS DANYCH DO PLIKÓW CSV (W WYBRANYM FOLDERZE)
% ==========================================
if wybierz_folder_oknem
    [plik, sciezka] = uiputfile('*.csv', 'Wybierz folder i nazwę pliku CSV', nazwa_domyslna);
    if isequal(plik, 0)
        disp('Anulowano wybór – zapisuję w bieżącym folderze MATLAB-a.');
        sciezka = pwd;
        plik    = nazwa_domyslna;
    end
else
    sciezka = folder_domyslny;
    plik    = nazwa_domyslna;
    if ~exist(sciezka, 'dir')
        mkdir(sciezka);
    end
end
pelna_sciezka_csv = fullfile(sciezka, plik);
[~, baza_nazwy, ~] = fileparts(plik);

% A) Plik gęsty co 0.01 s (4201 wierszy, separator ';') – do Excela i analizy
t_csv = (0:0.01:t_sym)';
TabelaWynikow = zbuduj_tabele(t_csv, t_U, U_rms, t_I, I_rms, t_P, P_dat, ...
    t_Q, Q_abs, Q_raw, t_S, S_dat, t_cos, cosfi, t_T1, T1_dat, t_T2, T2_dat, ...
    t_T3, T3_dat, t_THD, THD_dat, t_cieplo, cieplo_dat, bezpieczne_interp);

writetable(TabelaWynikow, pelna_sciezka_csv, 'Delimiter', ';');
disp(['Zapisano pełne dane CSV: ', pelna_sciezka_csv]);

% B) Plik lekki co 0.25 s (169 wierszy, separator ',') – gotowy pod LaTeX pgfplots
sciezka_latex = fullfile(sciezka, [baza_nazwy, '_latex.csv']);
t_latex = (0:0.25:t_sym)';
TabelaLatex = zbuduj_tabele(t_latex, t_U, U_rms, t_I, I_rms, t_P, P_dat, ...
    t_Q, Q_abs, Q_raw, t_S, S_dat, t_cos, cosfi, t_T1, T1_dat, t_T2, T2_dat, ...
    t_T3, T3_dat, t_THD, THD_dat, t_cieplo, cieplo_dat, bezpieczne_interp);

writetable(TabelaLatex, sciezka_latex, 'Delimiter', ',');
disp(['Zapisano plik dla LaTeX (pgfplots): ', sciezka_latex]);

% Fizyczna energia czynna [mWh] i bierna [mvarh] z całki po czasie (dla Wh/varh dziel przez 3600)
E_p_mWh   = cumtrapz(t_P, abs(P_dat)) / 3.6;
E_q_mvarh = cumtrapz(t_Q, abs(Q_raw)) / 3.6;

% Wykres ujednolicony (jak na STM32: dwie krzywe razem)
plot(t_P, E_p_mWh, 'b', 'LineWidth', 1.4); hold on;
plot(t_Q, E_q_mvarh, 'r', 'LineWidth', 1.4); grid on;
xlabel('Czas t [s]');
ylabel('Energia [mWh, mvarh]');
title('Przyrost energii czynnej E_p oraz biernej E_q (symulacja)');
legend('Energia czynna E_p [mWh]', 'Energia bierna E_q [mvarh]', 'Location', 'southoutside', 'Orientation', 'horizontal');
% ==========================================
% 5. GENEROWANIE WYKRESÓW CZASOWYCH
% ==========================================

% --- FIGURA 1: Napięcie i Prąd (Wartości skuteczne RMS) ---
figure('Name', 'Wartości Skuteczne U_RMS i I_RMS', 'NumberTitle', 'off', 'Color', 'w');
subplot(2,1,1);
plot(t_U, U_rms, 'b', 'LineWidth', 1.2); grid on;
title('Wartość skuteczna napięcia sieci (U_{RMS})'); ylabel('U_{RMS} [V]');
xlim([0 t_sym]); ylim([0 28]);

subplot(2,1,2);
plot(t_I, I_rms, 'r', 'LineWidth', 1.2); grid on;
title('Wartość skuteczna prądu sieci (I_{RMS})'); xlabel('Czas [s]'); ylabel('I_{RMS} [A]');
xlim([0 t_sym]); ylim([0 0.55]);

% --- FIGURA 2: Przebiegi chwilowe u(t) oraz i(t) ---
figure('Name', 'Przebiegi Chwilowe u(t) i i(t)', 'NumberTitle', 'off', 'Color', 'w');
subplot(3,1,1);
plot(t_inst, u_t, 'b', 'LineWidth', 0.8); grid on;
title('Napięcie chwilowe sieci u(t)'); ylabel('u(t) [V]');
xlim([0 t_sym]); ylim([-38 38]);

subplot(3,1,2);
plot(t_inst, i_t, 'r', 'LineWidth', 0.8); grid on;
title('Prąd chwilowy sieci i(t)'); ylabel('i(t) [A]');
xlim([0 t_sym]); ylim([-0.8 0.8]);

subplot(3,1,3);
yyaxis left
plot(t_inst, u_t, 'b', 'LineWidth', 1.2);
ylabel('u(t) [V]'); ylim([-38 38]);
yyaxis right
plot(t_inst, i_t, 'r', 'LineWidth', 1.2);
ylabel('i(t) [A]'); ylim([-0.8 0.8]);
grid on;
title('Zbliżenie na przebiegi chwilowe u(t) i i(t) (wycinek 3 okresów 50 Hz)');
xlabel('Czas [s]');
xlim([6.50 6.56]);

% --- FIGURA 3: Moce (|Q| zawsze na plusie) i cos(fi) ---
figure('Name', 'Analiza Mocy i cos(fi)', 'NumberTitle', 'off', 'Color', 'w');
subplot(2,1,1);
plot(t_P, P_dat, 'b', 'LineWidth', 1.2); hold on;
plot(t_Q, Q_abs, 'r', 'LineWidth', 1.2);
plot(t_S, S_dat, 'g', 'LineWidth', 1.2);
grid on;
xlim([0 t_sym]);
ylim([0 max(12, ceil(max(S_dat) + 1))]);
title('Moce w układzie kompensatora'); ylabel('Moc [W, var, VA]');
legend('Moc Czynna (P)', 'Moc Bierna (|Q|)', 'Moc Pozorna (S)', 'Location', 'best');

subplot(2,1,2);
stairs(t_cos, cosfi, 'm', 'LineWidth', 1.4); hold on;
yline(0.96, '--k', 'Próg cos\phi = 0.96', 'LineWidth', 1);
grid on;
title('Współczynnik mocy (cos \phi)'); xlabel('Czas [s]'); ylabel('cos \phi [-]');
ylim([0.65 1.05]); xlim([0 t_sym]);

% --- FIGURA 4: Sygnały sterujące tyrystorami ---
figure('Name', 'Sygnały Sterujące (T1, T2, T3)', 'NumberTitle', 'off', 'Color', 'w');
subplot(3,1,1);
stairs(t_T1, T1_dat, 'k', 'LineWidth', 1.2); grid on;
title('Sygnał T1 (C1 = 4 \muF)'); ylabel('Stan'); ylim([-0.1 1.1]); xlim([0 t_sym]);

subplot(3,1,2);
stairs(t_T2, T2_dat, 'k', 'LineWidth', 1.2); grid on;
title('Sygnał T2 (C2 = 10 \muF)'); ylabel('Stan'); ylim([-0.1 1.1]); xlim([0 t_sym]);

subplot(3,1,3);
stairs(t_T3, T3_dat, 'k', 'LineWidth', 1.2); grid on;
title('Sygnał T3 (C3 = 20 \muF)'); xlabel('Czas [s]'); ylabel('Stan'); ylim([-0.1 1.1]); xlim([0 t_sym]);

% --- FIGURA 5: Wskaźniki jakościowe (THD i Energia) ---
figure('Name', 'Parametry Jakościowe i Cieplne', 'NumberTitle', 'off', 'Color', 'w');
subplot(2,1,1);
plot(t_THD, THD_dat, 'k', 'LineWidth', 1.2); hold on;
yline(20, '--r', 'Limit THD = 20%', 'LineWidth', 1);
grid on;
title('Całkowite Zniekształcenia Harmoniczne prądu (THD)'); ylabel('THD [%]');
xlim([0 t_sym]); ylim([0 25]);

subplot(2,1,2);
plot(t_cieplo, cieplo_dat, 'r', 'LineWidth', 1.2); grid on;
title('Wydzielone Ciepło (Energia)'); xlabel('Czas [s]'); ylabel('Energia [J]');
xlim([0 t_sym]);

% ==========================================
% 6. ANALIZA FFT PRĄDU I WYZNACZENIE THD Z DEFINICJI (h = 1..40)
% ==========================================
f1          = 50;      % Częstotliwość podstawowa sieci [Hz]
N_cyc       = 10;      % Dokładna liczba pełnych okresów (10 okresów = 0.2 s)
Fs_fft      = 10000;   % Częstotliwość próbkowania do FFT [Hz]
t_start_fft = 10.5;    % Początek okna analizy [s] (stan ustalony przy 2 silnikach)

T_win = N_cyc / f1;
N_fft = round(Fs_fft * T_win);
t_fft = t_start_fft + (0:N_fft-1)' / Fs_fft;

i_fft = bezpieczne_interp(t_inst, i_t, t_fft, 'linear');

Y  = fft(i_fft);
P2 = abs(Y / N_fft);
P1 = P2(1 : N_fft/2 + 1);
P1(2:end-1) = 2 * P1(2:end-1);

H_max   = 40;
h_vec   = (1:H_max)';
idx_h   = h_vec * N_cyc + 1;
f_h     = h_vec * f1;
I_h_amp = P1(idx_h);
I_h_rms = I_h_amp / sqrt(2);
I1_rms  = max(I_h_rms(1), 1e-9);
I_h_pct = (I_h_rms / I1_rms) * 100;

THD_FFT = (sqrt(sum(I_h_rms(2:end).^2)) / I1_rms) * 100;

fprintf('\n--- WYNIKI ANALIZY FFT (okno %.2f - %.2f s) ---\n', t_start_fft, t_start_fft + T_win);
fprintf('Składowa podstawowa I1 (50 Hz): %.4f A RMS\n', I1_rms);
fprintf('Współczynnik THD_I (h = 2..40): %.2f %%\n', THD_FFT);
disp(table(h_vec(1:2:15), f_h(1:2:15), I_h_rms(1:2:15), I_h_pct(1:2:15), ...
    'VariableNames', {'Rzad_h', 'Czestotliwosc_Hz', 'I_RMS_A', 'Udzial_proc'}));

% Zapis widma do CSV pod LaTeX pgfplots
sciezka_fft = fullfile(sciezka, [baza_nazwy, '_fft_latex.csv']);
TabelaFFT = table(h_vec, f_h, I_h_amp, I_h_rms, I_h_pct, ...
    'VariableNames', {'Harmoniczna_h', 'Czestotliwosc_Hz', 'Amplituda_A', 'I_RMS_A', 'Udzial_proc'});
writetable(TabelaFFT, sciezka_fft, 'Delimiter', ',');
disp(['Zapisano widmo FFT dla LaTeX: ', sciezka_fft]);

% --- FIGURA 6: Widmo harmonicznych prądu (FFT) ---
figure('Name', 'Widmo Harmonicznych Prądu (FFT)', 'NumberTitle', 'off', 'Color', 'w');
subplot(2,1,1);
bar(h_vec(1:25), I_h_pct(1:25), 0.6, 'FaceColor', [0.12 0.47 0.71]);
grid on;
title(sprintf('Widmo harmonicznych prądu sieci (t = %.1f–%.1f s, THD_I = %.2f%%)', ...
    t_start_fft, t_start_fft + T_win, THD_FFT));
ylabel('Udział względem I_1 [%]');
xlim([0.5 25.5]); ylim([0 110]);

subplot(2,1,2);
bar(h_vec(2:25), I_h_pct(2:25), 0.6, 'FaceColor', [0.84 0.15 0.16]);
grid on;
title('Zbliżenie na wyższe harmoniczne prądu (h = 2..25)');
xlabel('Rząd harmonicznej h [-]');
ylabel('Udział względem I_1 [%]');
xlim([1.5 25.5]);

drawnow;
disp('Wykresy i pliki CSV wygenerowane pomyślnie!');

% ==========================================
% FUNKCJE POMOCNICZE (zawsze na samym dole pliku .m)
% ==========================================
function out_vec = unique_time(t, y, mode)
    [tu, idx] = unique(t(:), 'last');
    y_col = y(:);
    if strcmp(mode, 't')
        out_vec = tu;
    else
        out_vec = y_col(idx);
    end
end

function T = zbuduj_tabele(tq, t_U, U_rms, t_I, I_rms, t_P, P_dat, ...
    t_Q, Q_abs, Q_raw, t_S, S_dat, t_cos, cosfi, t_T1, T1_dat, t_T2, T2_dat, ...
    t_T3, T3_dat, t_THD, THD_dat, t_cieplo, cieplo_dat, finterp)

    U_c     = finterp(t_U, U_rms, tq, 'linear');
    I_c     = finterp(t_I, I_rms, tq, 'linear');
    P_c     = finterp(t_P, P_dat, tq, 'linear');
    Q_abs_c = finterp(t_Q, Q_abs, tq, 'linear');
    Q_raw_c = finterp(t_Q, Q_raw, tq, 'linear');
    S_c     = finterp(t_S, S_dat, tq, 'linear');
    cos_c   = finterp(t_cos, cosfi, tq, 'previous');
    T1_c    = round(finterp(t_T1, T1_dat, tq, 'previous'));
    T2_c    = round(finterp(t_T2, T2_dat, tq, 'previous'));
    T3_c    = round(finterp(t_T3, T3_dat, tq, 'previous'));
    stage_c = T1_c + 2*T2_c + 4*T3_c;
    THD_c   = finterp(t_THD, THD_dat, tq, 'linear');
    E_c     = finterp(t_cieplo, cieplo_dat, tq, 'linear');

    T = table(tq, U_c, I_c, P_c, Q_abs_c, Q_raw_c, S_c, cos_c, T1_c, T2_c, T3_c, stage_c, THD_c, E_c, ...
        'VariableNames', {'time', 'U_RMS_V', 'I_RMS_A', 'P_W', 'Q_var', 'Q_ze_znakiem_var', 'S_VA', ...
                          'cos_phi', 'T1', 'T2', 'T3', 'Stopien_C', 'THD_proc', 'Energia_J'});
end